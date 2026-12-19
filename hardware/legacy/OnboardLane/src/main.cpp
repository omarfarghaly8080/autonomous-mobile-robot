#include <Arduino.h>
#include <Preferences.h>
#include <esp_camera.h>
#include <img_converters.h>

// Matrix maps ground coordinates in centimetres to pixels in the fixed camera.
Preferences settings;
float H[9];
bool calibrated = false;

void printPixel(float x, float y) {
  float w=H[6]*x+H[7]*y+H[8];
  Serial.printf("[%d,%d]", (int)lroundf((H[0]*x+H[1]*y+H[2])/w),
                           (int)lroundf((H[3]*x+H[4]*y+H[5])/w));
}

bool boundaryPair(camera_fb_t *frame, float depth, float &left, float &right) {
  int count = 0, start = -1;
  for (int i = 0; i <= 140; ++i) {
    float x = (i-70)*0.5f;
    float w = H[6]*x + H[7]*depth + H[8];
    if (!isfinite(w) || fabsf(w)<0.001f) return false;
    int u = lroundf((H[0]*x+H[1]*depth+H[2])/w);
    int v = lroundf((H[3]*x+H[4]*depth+H[5])/w);
    bool visible = u>=0 && u<(int)frame->width && v>=0 && v<(int)frame->height;
    bool dark = visible && frame->buf[v*frame->width+u]<80;
    if (dark && start<0) start=i;
    if (!dark && start>=0) {
      int width=i-start;
      if (visible && start>0 && width>=2 && width<=12) {
        if (++count==1) left=x-0.25f;
        else if (count==2) right=(start-70)*0.5f-0.25f;
      }
      start=-1;
    }
  }
  return count==2 && right-left>15 && right-left<60;
}

void setup() {
  Serial.begin(115200);
  camera_config_t c{};
  c.pin_pwdn=-1; c.pin_reset=-1; c.pin_xclk=15;
  c.pin_sccb_sda=4; c.pin_sccb_scl=5;
  c.pin_d0=11; c.pin_d1=9; c.pin_d2=8; c.pin_d3=10;
  c.pin_d4=12; c.pin_d5=18; c.pin_d6=17; c.pin_d7=16;
  c.pin_vsync=6; c.pin_href=7; c.pin_pclk=13;
  c.xclk_freq_hz=20000000; c.ledc_timer=LEDC_TIMER_0; c.ledc_channel=LEDC_CHANNEL_0;
  c.pixel_format=PIXFORMAT_GRAYSCALE; c.frame_size=FRAMESIZE_QQVGA;
  c.fb_count=1; c.fb_location=CAMERA_FB_IN_DRAM;
  auto error=esp_camera_init(&c);
  if (error!=ESP_OK) {
    while (true) {Serial.printf("CAMERA_ERROR %x\n",error); delay(1000);}
  }
  settings.begin("lane",false);
  calibrated=settings.getBytesLength("ground")==sizeof(H) &&
             settings.getBytes("ground",H,sizeof(H))==sizeof(H);
}

void loop() {
  String cmd;
  if (Serial.available()) { cmd=Serial.readStringUntil('\n'); cmd.trim(); }
  if (cmd.startsWith("CAL ")) {
    float m[9];
    if (sscanf(cmd.c_str()+4,"%f %f %f %f %f %f %f %f %f",
        m,m+1,m+2,m+3,m+4,m+5,m+6,m+7,m+8)==9 &&
        settings.putBytes("ground",m,sizeof(m))==sizeof(m)) {
      memcpy(H,m,sizeof(H)); calibrated=true; Serial.println("CAL_OK");
    }
  }
  auto *frame=esp_camera_fb_get();
  if (!frame) {Serial.println("{\"valid\":false}"); delay(50); return;}
  if (cmd=="SNAP") {
    Serial.printf("FRAME %u %u\n",(unsigned)frame->width,(unsigned)frame->height);
    Serial.write(frame->buf,frame->width*frame->height); Serial.println();
  } else {
    float l,r,fl,fr;
    bool valid=calibrated && boundaryPair(frame,4,l,r) && boundaryPair(frame,17,fl,fr);
    bool preview=cmd=="VIEW";
    uint8_t *jpeg=nullptr;
    size_t length=0;
    if (preview && !frame2jpg(frame,70,&jpeg,&length)) {
      Serial.println("VIEW_ERROR");
      esp_camera_fb_return(frame);
      delay(60);
      return;
    }
    if (preview) Serial.printf("VIEW %u ",(unsigned)length);
    if (valid) {
      float steer=constrain((fl+fr)/(fr-fl),-1.f,1.f);
      Serial.printf("{\"valid\":true,\"left_cm\":%.1f,\"right_cm\":%.1f,\"steering\":%.3f",-l,r,steer);
      if (preview) {
        Serial.print(",\"edges\":[");
        printPixel(l,4); Serial.print(","); printPixel(r,4); Serial.print(",");
        printPixel(fl,17); Serial.print(","); printPixel(fr,17); Serial.print("]");
      }
      Serial.println("}");
    } else Serial.println("{\"valid\":false}");
    if (preview) { Serial.write(jpeg,length); free(jpeg); }
  }
  esp_camera_fb_return(frame);
  delay(60);
}
