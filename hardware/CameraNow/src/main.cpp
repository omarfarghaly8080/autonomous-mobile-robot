#include <Arduino.h>
#include <esp_camera.h>
#include <img_converters.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>

uint8_t host[]={0x80,0xF3,0xDA,0x54,0x76,0x74};
volatile uint32_t ack=0,failed=0;
void sent(const esp_now_send_info_t*,esp_now_send_status_t status){
  if(status==ESP_NOW_SEND_SUCCESS) ++ack; else ++failed;
}
bool radio(){
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.disconnect();
  delay(100);
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr,host,6);
  peer.channel=1;
  peer.ifidx=WIFI_IF_STA;
  return esp_wifi_set_channel(1,WIFI_SECOND_CHAN_NONE)==ESP_OK &&
    esp_now_init()==ESP_OK && esp_now_register_send_cb(sent)==ESP_OK &&
    esp_now_add_peer(&peer)==ESP_OK;
}
// Saved A4 ground coordinates to 160 x 120 raw image
float H[]={4.04032197f,.940492437f,81.0622504f,.0439808387f,-.918273857f,86.8218522f,-.0014315894f,.010486931f,1};
Preferences prefs;
bool scan(camera_fb_t *f,float y,int threshold,float &l,float &r){
  int start=-1; l=r=100;
  for(int i=0;i<=280;i++){
    float x=(i-140)*.25f,w=H[6]*x+H[7]*y+H[8];
    int u=lroundf((H[0]*x+H[1]*y+H[2])/w);
    int v=lroundf((H[3]*x+H[4]*y+H[5])/w);
    bool inside=u>=0 && u<160 && v>=0 && v<120;
    if(inside && f->buf[v*160+u]<threshold){
      if(start<0)start=i;
    }else{
      if(inside && start>0 && i-start>=2 && i-start<=20){
        float mid=(start+i-1-280)*.125f;
        if(mid<0)l=fminf(l,-mid); else r=fminf(r,mid);
      }
      start=-1;
    }
  }
  return l<35 && r<35 && l>0 && r>0 && l+r>15 && l+r<60;
}
bool measure(camera_fb_t *f,float *out){
  unsigned hist[256]={};
  for(int i=0;i<19200;i+=4)hist[f->buf[i]]++;
  int med=0,total=0;
  while(med<255 && (total+=hist[med])<2400)med++;
  int threshold=constrain(int(med*.62f),45,115);
  float l=0,r=0,a,b;
  int count=0;
  for(int d=27;d<=33;d++){
    if(scan(f,d,threshold,a,b)){
      if(count && (fabsf(l/count-a)>3 || fabsf(r/count-b)>3))continue;
      l+=a;r+=b;count++;
    }
  }
  if(count<4)return false;
  out[0]=l/count;out[1]=r/count;
  return true;
}
const char* AP_SSID = "AMR_CAR";
#include "RobotSecrets.h"
#include <WebServer.h>
WebServer video(80);
SemaphoreHandle_t lockFrame;
uint8_t picture[16384],tx[16384],scratch[16384];
size_t pictureSize=0;
uint32_t pictureAt=0;
void serveFrames(void*){
  video.on("/frame.jpg",[](){
    video.sendHeader("Cache-Control","no-store");
    xSemaphoreTake(lockFrame,portMAX_DELAY);
    size_t n=millis()-pictureAt<800 ? pictureSize:0;
    if(n)memcpy(tx,picture,n);
    xSemaphoreGive(lockFrame);
    if(!n){video.send(503,"text/plain","No new frame");return;}
    video.setContentLength(n);
    video.send(200,"image/jpeg","");
    video.client().write(tx,n);
  });
  video.begin();
  for(;;){video.handleClient();delay(3);}
}
void videoStart(){
  WiFi.setSleep(false);
  WiFi.config(IPAddress(192,168,4,200),IPAddress(192,168,4,1),IPAddress(255,255,255,0));
  lockFrame=xSemaphoreCreateMutex();
  if(lockFrame)xTaskCreate(serveFrames,"preview",6144,nullptr,1,nullptr);
}
size_t encoded=0;
size_t appendJpeg(void*,size_t index,const void* data,size_t n){
  if(!data || !n || index+n>sizeof scratch)return 0;
  memcpy(scratch+index,data,n);
  encoded=index+n;
  return n;
}
bool encodeFrame(camera_fb_t *f){
  encoded=0;
  return f && frame2jpg_cb(f,74,appendJpeg,nullptr) && encoded>2 &&
    scratch[encoded-2]==255 && scratch[encoded-1]==217;
}
void videoTick(camera_fb_t *f){
  static uint32_t retry=0,last=0;
  if(!WiFi.isConnected()){
    if(!retry || millis()-retry>8000){
      retry=millis();
      WiFi.begin(AP_SSID,AP_PASS,1);
    }
    return;
  }
  if(!f || !lockFrame || millis()-last<130)return;
  last=millis();
  uint8_t *buf=nullptr;size_t n=0;
  if(encodeFrame(f)){n=encoded;
    xSemaphoreTake(lockFrame,portMAX_DELAY);
    memcpy(picture,scratch,n);pictureSize=n;pictureAt=millis();
    xSemaphoreGive(lockFrame);
  }
  free(buf);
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

  prefs.begin("laneNow",false);
  if(prefs.getBytesLength("H")==sizeof H)prefs.getBytes("H",H,sizeof H);
  if(!radio()){Serial.println("RADIO_ERROR");delay(2000);ESP.restart();}
  Serial.println(WiFi.macAddress());videoStart();
}
void loop(){
  String cmd;
  if(Serial.available()){cmd=Serial.readStringUntil('\n');cmd.trim();}
  if(cmd.startsWith("CAL ")){
    float m[9];
    if(sscanf(cmd.c_str()+4,"%f %f %f %f %f %f %f %f %f",m,m+1,m+2,m+3,m+4,m+5,m+6,m+7,m+8)==9 &&
       prefs.putBytes("H",m,sizeof m)==sizeof m){memcpy(H,m,sizeof H);Serial.println("CAL_OK");}
  }
  auto *f=esp_camera_fb_get();
  float data[2]={-1,-1};
  bool ok=f && measure(f,data);
  if(esp_now_send(host,(uint8_t*)data,sizeof data)!=ESP_OK)++failed;
  if(cmd=="SNAP" && f){
    Serial.println("FRAME 160 120"); Serial.write(f->buf,19200); Serial.println();
  }else{
    uint8_t *jpeg=nullptr;size_t len=0;
    if(cmd=="VIEW"){
      if(!encodeFrame(f))Serial.println("VIEW_ERROR");
      else {jpeg=scratch;len=encoded;Serial.printf("VIEW %u ",(unsigned)len);}
    }
    Serial.printf("{\"valid\":%s,\"left_cm\":%.2f,\"right_cm\":%.2f,\"ack\":%lu,\"failed\":%lu}\n",ok?"true":"false",data[0],data[1],(unsigned long)ack,(unsigned long)failed);
    if(jpeg){Serial.write(jpeg,len);}
  }
  videoTick(f); if(f)esp_camera_fb_return(f);
  delay(80);
}




