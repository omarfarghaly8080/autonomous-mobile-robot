#include "Sensors.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ============================================================================
// 1. إعدادات Wi-Fi (نقطة وصول من الـ ESP32)
// ============================================================================
const char* AP_SSID = "AMR_CAR";
#include "RobotSecrets.h"

// ============================================================================
// 2. توصيلات البنّات (بدون كاميرا وبدون IMU)
// ============================================================================
// المواتير (ZK-5AD)
const int ZK5AD_L_IN3 = 26;   // الموتور الشمال - لقدام (D0_PIN)
const int ZK5AD_L_IN4 = 25;   // الموتور الشمال - لورا   (D1_PIN)
const int ZK5AD_R_IN1 = 27;   // الموتور اليمين - لقدام (D2_PIN)
const int ZK5AD_R_IN2 = 32;   // الموتور اليمين - لورا   (D3_PIN)

// الـ Encoders (x4 Quadrature)
#define RIGHT_ENC_A   13
#define RIGHT_ENC_B   33
#define LEFT_ENC_A    19
#define LEFT_ENC_B    18

const int LEFT_ENC_DIR  = 1;
const int RIGHT_ENC_DIR = 1;

// حساس الـ Ultrasonic (HC-SR04)
#define US_TRIG_PIN   12
#define US_ECHO_PIN   14      // لازم Voltage Divider (5V -> 3.3V)

// ============================================================================
// 3. أبعاد العربية وإعدادات تفادي العائق
// ============================================================================
const float WHEEL_RADIUS        = 0.03f;
const float WHEEL_SEPARATION    = 0.26f;
const float MAX_MOTOR_RPM       = 110.0f;
const float WHEEL_CIRC          = 2.0f * PI * WHEEL_RADIUS;

const float LANE_WIDTH_M        = 0.40f;
const float SWITCH_LEN_M        = 0.95f;
const float SAFE_SWITCH_DIST_M  = 0.60f;
const float COOLDOWN_AFTER_SW_M = 1.20f;
const float EMERG_STOP_FOLLOW_M = 0.28f;
const float EMERG_STOP_SWITCH_M = 0.18f;
const int   OBS_CONFIRM_REQ     = 3;

const float CRUISE_SPEED_MPS    = 0.20f;
const float SWITCH_SPEED_MPS    = 0.16f;
const float KP_HOLD_YAW         = 2.20f;

float TICKS_PER_REV             = 360.0f;
float Kp_motor                  = 0.32f;
float Ki_motor                  = 0.45f;

// ============================================================================
// 4. صفحة الموبايل (START / STOP / RESET)
// ============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>AMR • Drive</title><style>
*{box-sizing:border-box}body{margin:0;background:#091317;color:#eef6f5;font:15px system-ui}main{max-width:1050px;margin:auto;padding:18px}header,section,nav,.row{display:flex;align-items:center;justify-content:space-between;gap:10px}header{padding:8px 0 20px;font-size:19px}small,h2{font-size:12px;letter-spacing:1.4px;color:#99b8bc}h2{margin:0 0 14px}article,figure{margin:0;border:1px solid #284048;background:#102128;border-radius:16px;padding:16px}section{display:grid;grid-template-columns:1.2fr 1fr;align-items:start}article{margin-bottom:10px}.row{padding:6px 0;border-bottom:1px solid #1d333a;color:#a8c3c6}b{color:#fff;font-variant-numeric:tabular-nums}strong{color:#6eeac6}img{width:100%;aspect-ratio:4/3;display:block;border-radius:9px;background:black}nav{position:sticky;bottom:0;background:#091317;padding:14px 0;z-index:2}button{border:0;border-radius:12px;background:#284048;color:white;font:bold 16px system-ui;flex:1;padding:16px 0}#stop{background:#ef534e;flex:1.4}#start{background:#6eeac6;color:#071b18}button:disabled{opacity:.4}#note{color:#ffc58e;padding:10px 0}#pair{font-size:20px;margin:10px 0}figure{margin-bottom:10px}@media(max-width:680px){section{grid-template-columns:1fr}main{padding:12px}nav{position:fixed;left:10px;right:10px}body{padding-bottom:95px}}
</style><main><header><b>AMR / DRIVE</b><strong id="state">Connecting</strong></header>
<section><div><figure><h2 id="vid">CAMERA • CONNECTING</h2><img id="feed" alt="Waiting for camera"><div id="pair">—</div><small id="link"></small></figure><article id="range"></article><div id="note"></div></div>
<div><article id="drive"></article><article id="pose"></article><article id="system"></article></div></section>
<nav><button id="start" disabled>Start</button><button id="stop">STOP</button><button id="reset">Reset</button></nav></main>
<script>
const el=id=>document.getElementById(id),feed=el('feed');
let last=0;
function frame(){feed.src='http://192.168.4.200/frame.jpg?t='+Date.now()}
feed.onload=()=>{last=Date.now();feed.style.opacity=1;el('vid').textContent='CAMERA • LIVE';setTimeout(frame,160)}
feed.onerror=()=>setTimeout(frame,800);frame();
setInterval(()=>{if(Date.now()-last>1500){el('vid').textContent='CAMERA • OFFLINE';feed.style.opacity=.2}},500)
function card(id,title,rows){el(id).innerHTML='<h2>'+title+'</h2>'+rows.map(([k,v])=>'<div class="row">'+k+'<b>'+v+'</b></div>').join('')}
const cm=x=>x>0?(100*x).toFixed(1)+' cm':'No echo';
async function poll(){
try{
let d=await (await fetch('/status',{cache:'no-store',signal:AbortSignal.timeout(1400)})).json();
el('state').textContent=d.st;el('start').disabled=!!d.running||!d.rangeOK||d.us<=.28||d.raw<=.28;
el('pair').textContent=d.cam==='valid'?'L '+d.leftCm+' cm   /   R '+d.rightCm+' cm':d.cam;
el('link').textContent='ESP-NOW • '+d.packets+' packets • '+(d.packets?d.age+' ms ago':'waiting');
card('range','ULTRASONIC',[['Filtered',d.rangeOK?cm(d.us):'Unavailable'],['Raw',cm(d.raw)],['Rejected',d.errors],['Switch threshold','60 cm'],['Confirmations',d.hits+' / 3'],['Obstacle',!d.rangeOK?'Unknown':d.obs?'Detected':'Clear']]);
card('drive','DRIVE   /   LEFT · RIGHT',[['Lane assist',d.guard>0?'Gentle left':d.guard<0?'Gentle right':'Off'],['Target lane',d.lane],['PWM',d.pL+' / '+d.pR],['Wheel RPM',d.rpmL+' / '+d.rpmR],['Encoder ticks',d.tL+' / '+d.tR],['Speed',d.v+' m/s'],['Turn rate',d.w+' rad/s']]);
card('pose','POSITION & IMU',[['X / Y',d.x+' / '+d.y+' m'],['Encoder yaw',d.yaw+' rad'],['Gyro yaw',d.imu?d.gyroYaw+'°':'Unavailable'],['Gyro rate',d.imu?d.rate+'°/s':'—'],['Z bias',d.imu?d.bias+' counts':'—']]);
card('system','HOST',[['Uptime',d.uptime+' s'],['Wi-Fi clients',d.clients]]);
el('note').textContent=!d.rangeOK?'Waiting for valid range readings':d.us<=.28?'Obstacle too close':'';
}catch{el('state').textContent='Host offline';el('start').disabled=true;el('pair').textContent='No current data';el('link').textContent='';for(let i of ['range','drive','pose','system'])el(i).textContent='Offline'}
setTimeout(poll,300)}
for(const id of ['start','stop','reset'])el(id).onclick=async()=>{try{let r=await fetch('/'+id,{cache:'no-store'});if(!r.ok)alert(await r.text())}catch{alert('Command unconfirmed. Check host connection.')}}
poll()
</script></html>
)rawliteral";

// ============================================================================
// 5. متغيرات الحالة
// ============================================================================
WebServer server(80);

enum RobotState { ST_IDLE = 0, ST_FOLLOW = 1, ST_SWITCH = 2, ST_EMERG = 3 };
#include "LaneGuard.h"
LaneGuard guardLane;
RobotState state = ST_IDLE;

int   target_lane       = 1;
float switch_dir        = 1.0f;

static const int8_t QUAD_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t ticks_L    = 0;
volatile int32_t ticks_R    = 0;
volatile uint8_t leftState  = 0;
volatile uint8_t rightState = 0;
long total_ticks_R = 0;
long total_ticks_L = 0;

float odom_x = 0.0f, odom_y = 0.0f, odom_yaw = 0.0f;
float track_yaw = 0.0f;
float last_switch_x = 0.0f, last_switch_y = 0.0f;
bool  has_switched_once = false;
float sw_x = 0.0f, sw_y = 0.0f, sw_yaw = 0.0f;

float integral_R = 0.0f, integral_L = 0.0f;
float v_act = 0.0f, w_act = 0.0f;
int   pwm_R = 0, pwm_L = 0;

float us_dist_m=-1, rawUS=-1, rpmL=0,rpmR=0;
uint32_t lastEcho=0,errorsUS=0,runAt=0;
int samples=0;
bool rangeReady(){return samples>=3 && millis()-lastEcho<350;}

int   obs_switch_count = 0;
int   obs_emerg_count  = 0;

unsigned long last_ctrl_time  = 0;
unsigned long last_us_time    = 0;
unsigned long last_print_time = 0;

// ============================================================================
// 6. PWM + Encoders + Motors + Ultrasonic
// ============================================================================
void pwmAttach(int pin, int channel, int freq, int bits) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttachChannel(pin, freq, bits, channel);
#else
  ledcSetup(channel, freq, bits);
  ledcAttachPin(pin, channel);
#endif
}

void pwmWrite(int pin, int channel, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
#endif
}

void setZK5ADMotor(int pinFwd, int chFwd, int pinRev, int chRev, int pwmVal) {
  int pwm = constrain(abs(pwmVal), 0, 255);
  if (pwmVal > 0) {
    pwmWrite(pinRev, chRev, 0);
    pwmWrite(pinFwd, chFwd, pwm);
  } else if (pwmVal < 0) {
    pwmWrite(pinFwd, chFwd, 0);
    pwmWrite(pinRev, chRev, pwm);
  } else {
    pwmWrite(pinFwd, chFwd, 0);
    pwmWrite(pinRev, chRev, 0);
  }
}

void driveMotors(int leftPwm, int rightPwm) {
  setZK5ADMotor(ZK5AD_L_IN3, 0, ZK5AD_L_IN4, 1, leftPwm);
  setZK5ADMotor(ZK5AD_R_IN1, 2, ZK5AD_R_IN2, 3, rightPwm);
}

float wrapAngle(float a) {
  return atan2f(sinf(a), cosf(a));
}

void IRAM_ATTR leftISR() {
  uint8_t newState = (digitalRead(LEFT_ENC_A) << 1) | digitalRead(LEFT_ENC_B);
  portENTER_CRITICAL_ISR(&encMux);
  ticks_L += QUAD_TABLE[(leftState << 2) | newState];
  leftState = newState;
  portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR rightISR() {
  uint8_t newState = (digitalRead(RIGHT_ENC_A) << 1) | digitalRead(RIGHT_ENC_B);
  portENTER_CRITICAL_ISR(&encMux);
  ticks_R += QUAD_TABLE[(rightState << 2) | newState];
  rightState = newState;
  portEXIT_CRITICAL_ISR(&encMux);
}

void setupEncoders() {
  pinMode(LEFT_ENC_A,  INPUT_PULLUP);
  pinMode(LEFT_ENC_B,  INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);

  leftState  = (digitalRead(LEFT_ENC_A)  << 1) | digitalRead(LEFT_ENC_B);
  rightState = (digitalRead(RIGHT_ENC_A) << 1) | digitalRead(RIGHT_ENC_B);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A),  leftISR,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B),  leftISR,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), rightISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), rightISR, CHANGE);
}

float readUltrasonicMeters() {
  digitalWrite(US_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG_PIN, LOW);

  unsigned long duration = pulseIn(US_ECHO_PIN, HIGH, 15000);
  if (duration == 0) return -1;
  float dist_m = (duration * 0.000343f) * 0.5f;
  return (dist_m >= 0.02f && dist_m <= 2.50f) ? dist_m : -1;
}

void stopMotorsOnly(RobotState nextState = ST_IDLE) {
  guardLane.clear(packets); state = nextState;
  integral_R = 0.0f; integral_L = 0.0f;
  pwm_R = 0; pwm_L = 0;
  driveMotors(0, 0);
}

void resetAll() {
  stopMotorsOnly(ST_IDLE);
  portENTER_CRITICAL(&encMux);
  ticks_R = 0; ticks_L = 0;
  portEXIT_CRITICAL(&encMux);
  total_ticks_R = 0; total_ticks_L = 0;
  odom_x = 0.0f; odom_y = 0.0f; odom_yaw = 0.0f;
  track_yaw = 0.0f;
  last_switch_x = 0.0f; last_switch_y = 0.0f;
  has_switched_once = false;
  target_lane = 1;
  obs_switch_count = 0; obs_emerg_count = 0;
}

void startRun() {
  resetAll();
  runAt=millis(); state = ST_FOLLOW;
}

// ============================================================================
// 7. مسارات HTTP
// ============================================================================
void handleRoot()   { server.send(200, "text/html; charset=utf-8", INDEX_HTML); }
void handleStart()  {
  if(state==ST_SWITCH || state==ST_FOLLOW || !rangeReady() || us_dist_m<=EMERG_STOP_FOLLOW_M || rawUS<=EMERG_STOP_FOLLOW_M){
    server.send(409,"text/plain","Check range sensor, clearance or run state");return;
  }
  startRun(); server.send(200, "text/plain", "STARTED"); }
void handleStop()   { stopMotorsOnly(ST_IDLE); server.send(200, "text/plain", "STOPPED"); }
void handleReset()  { resetAll(); server.send(200, "text/plain", "RESET"); }

void handleStatus() {
  const char* stStr = (state == ST_IDLE)   ? "IDLE" :
                      (state == ST_FOLLOW) ? "FOLLOW" :
                      (state == ST_SWITCH) ? "SWITCH" : "EMERG_STOP";
  int running = (state == ST_FOLLOW || state == ST_SWITCH) ? 1 : 0;
  int obs = (obs_switch_count >= OBS_CONFIRM_REQ || obs_emerg_count >= OBS_CONFIRM_REQ) ? 1 : 0;

  char json[1024]; bool good=strcmp(laneStatus(),"valid")==0;
  snprintf(json, sizeof(json),
           "{\"st\":\"%s\",\"running\":%d,\"lane\":%d,\"us\":%.2f,\"obs\":%d,"
           "\"tR\":%ld,\"tL\":%ld,\"pR\":%d,\"pL\":%d,\"x\":%.2f,\"y\":%.2f,\"yaw\":%.2f,\"cam\":\"%s\",\"leftCm\":%.2f,\"rightCm\":%.2f,\"imu\":%d,\"gyroYaw\":%.2f}",
           stStr, running, target_lane, us_dist_m, obs,
           total_ticks_R, total_ticks_L, pwm_R, pwm_L, odom_x, odom_y, odom_yaw, laneStatus(),good?lanes.leftCm:-1,good?lanes.rightCm:-1,gyroValid,yawAngle);
  size_t pos=strlen(json)-1;
  snprintf(json+pos,sizeof(json)-pos,R"(,"rangeOK":%d,"raw":%.3f,"errors":%lu,"age":%lu,"packets":%lu,"rate":%.2f,"bias":%.2f,"v":%.3f,"w":%.3f,"rpmL":%.1f,"rpmR":%.1f,"clients":%d,"uptime":%lu,"hits":%d,"guard":%.3f})",
    rangeReady(),rawUS,(unsigned long)errorsUS,packets?millis()-lanes.received:0UL,packets,gyroRate,gyroZoffset,v_act,w_act,rpmL,rpmR,WiFi.softAPgetStationNum(),millis()/1000UL,obs_switch_count,guardLane.turn);
  server.sendHeader("Cache-Control","no-store");
  server.send(200, "application/json", json);
}

// ============================================================================
// 8. SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(ZK5AD_L_IN3, OUTPUT);
  pinMode(ZK5AD_L_IN4, OUTPUT);
  pinMode(ZK5AD_R_IN1, OUTPUT);
  pinMode(ZK5AD_R_IN2, OUTPUT);
  digitalWrite(ZK5AD_L_IN3, LOW);
  digitalWrite(ZK5AD_L_IN4, LOW);
  digitalWrite(ZK5AD_R_IN1, LOW);
  digitalWrite(ZK5AD_R_IN2, LOW);

  pwmAttach(ZK5AD_L_IN3, 0, 1000, 8);
  pwmAttach(ZK5AD_L_IN4, 1, 1000, 8);
  pwmAttach(ZK5AD_R_IN1, 2, 1000, 8);
  pwmAttach(ZK5AD_R_IN2, 3, 1000, 8);
  driveMotors(0, 0);

  setupEncoders();

  pinMode(US_TRIG_PIN, OUTPUT);
  digitalWrite(US_TRIG_PIN, LOW);
  pinMode(US_ECHO_PIN, INPUT);

  WiFi.mode(WIFI_AP_STA); WiFi.setAutoReconnect(false); WiFi.disconnect();
  WiFi.softAP(AP_SSID, AP_PASS, 1);
  WiFi.setSleep(false);
  latest=xQueueCreate(1,sizeof(Reading));
  radioOK=latest && esp_now_init()==ESP_OK && esp_now_register_recv_cb(receiveLane)==ESP_OK;
  Serial.println(WiFi.macAddress());
  imuOK=initImu();
  prevT=micros();
  Serial.print("AP Ready: ");
  Serial.print(AP_SSID);
  Serial.print(" | IP: ");
  Serial.println(WiFi.softAPIP());

  server.on("/",       handleRoot);
  server.on("/start",  handleStart);
  server.on("/stop",   handleStop);
  server.on("/reset",  handleReset);
  server.on("/status", handleStatus);
  server.begin();

  last_ctrl_time  = millis();
  last_us_time    = millis();
  last_print_time = millis();
}

// ============================================================================
// 9. LOOP
// ============================================================================
void loop() {
  updateSensors(); server.handleClient();
  if(state==ST_IDLE && Serial.available() && Serial.read()=='V'){
    WiFiClient probe;
    if(probe.connect(IPAddress(192,168,4,200),80,800)){
      probe.setTimeout(1000);
      probe.print("GET /frame.jpg HTTP/1.0\r\nHost: 192.168.4.200\r\n\r\n");
      String status=probe.readStringUntil('\n');
      if(probe.find("\r\n\r\n")){
        uint8_t sig[2]={};probe.readBytes(sig,2);
        Serial.printf("VIDEO %s JPEG %02x%02x\n",status.c_str(),sig[0],sig[1]);
      }
      probe.stop();
    }else Serial.println("VIDEO unreachable");
  }
  unsigned long now = millis();

  if(now-last_us_time>=65){
    static float history[3]; static int index=0;
    last_us_time=now;
    rawUS=readUltrasonicMeters();
    if(millis()-lastEcho>=350){
      samples=0;obs_switch_count=obs_emerg_count=0;
    }
    if(rawUS<0){++errorsUS;}
    else {
      lastEcho=millis();
      history[index]=rawUS; index=(index+1)%3;
      samples=min(samples+1,3);
      float lim=state==ST_SWITCH?EMERG_STOP_SWITCH_M:EMERG_STOP_FOLLOW_M;
      obs_emerg_count=rawUS<=lim?min(3,obs_emerg_count+1):0;
      if(samples==3){
        float a=history[0],b=history[1],c=history[2];
        us_dist_m=max(min(a,b),min(max(a,b),c));
        obs_switch_count=(us_dist_m<=SAFE_SWITCH_DIST_M && rawUS<=SAFE_SWITCH_DIST_M)
          ?min(OBS_CONFIRM_REQ,obs_switch_count+1):0;
      }
    }
  }
  if((state==ST_FOLLOW || state==ST_SWITCH) && !rangeReady())stopMotorsOnly(ST_EMERG);
  if (now - last_ctrl_time >= 20) {
    float dt = (now - last_ctrl_time) / 1000.0f;
    if (dt <= 0.0f) dt = 0.02f;
    last_ctrl_time = now;

    portENTER_CRITICAL(&encMux);
    long d_ticks_R = (long)ticks_R * RIGHT_ENC_DIR;
    long d_ticks_L = (long)ticks_L * LEFT_ENC_DIR;
    ticks_R = 0; ticks_L = 0;
    portEXIT_CRITICAL(&encMux);

    total_ticks_R += d_ticks_R;
    total_ticks_L += d_ticks_L;

    float rev_R     = (float)d_ticks_R / TICKS_PER_REV;
    float rev_L     = (float)d_ticks_L / TICKS_PER_REV;
    float rpm_R_act = (rev_R / dt) * 60.0f;
    float rpm_L_act = (rev_L / dt) * 60.0f;
    rpmL+=0.25f*(rpm_L_act-rpmL); rpmR+=0.25f*(rpm_R_act-rpmR);
    float v_R_act   = (rev_R * WHEEL_CIRC) / dt;
    float v_L_act   = (rev_L * WHEEL_CIRC) / dt;

    v_act = 0.5f * (v_R_act + v_L_act);
    w_act = (v_R_act - v_L_act) / WHEEL_SEPARATION;

    float ds        = v_act * dt;
    float dyaw      = w_act * dt;
    float prev_syaw = wrapAngle(odom_yaw - track_yaw);
    float mid_yaw   = odom_yaw + 0.5f * dyaw;

    odom_x  += ds * cosf(mid_yaw);
    odom_y  += ds * sinf(mid_yaw);
    odom_yaw = wrapAngle(odom_yaw + dyaw);

    if (state == ST_SWITCH) {
      float mid_syaw = prev_syaw + 0.5f * dyaw;
      sw_x  += ds * cosf(mid_syaw);
      sw_y  += ds * sinf(mid_syaw);
      sw_yaw = wrapAngle(odom_yaw - track_yaw);
    }

    if (state == ST_IDLE || state == ST_EMERG) {
      driveMotors(0, 0);
      return;
    }

    if (obs_emerg_count >= OBS_CONFIRM_REQ) {
      stopMotorsOnly(ST_EMERG);
      return;
    }

    float target_v = 0.0f;
    float target_w = 0.0f;

    if (state == ST_FOLLOW) {
      float dist_since_sw = hypotf(odom_x - last_switch_x, odom_y - last_switch_y);
      bool cooldown_ok = (!has_switched_once) || (dist_since_sw >= COOLDOWN_AFTER_SW_M);

      if (cooldown_ok && obs_switch_count >= OBS_CONFIRM_REQ) {
        guardLane.clear(packets); state = ST_SWITCH;
        switch_dir = (target_lane == 1) ? 1.0f : -1.0f;
        sw_x = 0.0f; sw_y = 0.0f;
        sw_yaw = wrapAngle(odom_yaw - track_yaw);
      } else {
        target_v = CRUISE_SPEED_MPS;
        target_w = guardLane.step(packets,millis()-lanes.received,lanes.leftCm,lanes.rightCm,dt);
      }
    }

    if (state == ST_SWITCH) {
      float s = constrain(sw_x, 0.0f, SWITCH_LEN_M);
      float p = (PI * s) / SWITCH_LEN_M;

      float y_ref   = switch_dir * (LANE_WIDTH_M * 0.5f) * (1.0f - cosf(p));
      float dy_ds   = switch_dir * (PI * LANE_WIDTH_M / (2.0f * SWITCH_LEN_M)) * sinf(p);
      float d2y_ds2 = switch_dir * (PI * PI * LANE_WIDTH_M / (2.0f * SWITCH_LEN_M * SWITCH_LEN_M)) * cosf(p);

      float yaw_ref = atanf(dy_ds);
      float kappa   = d2y_ds2 / powf(1.0f + dy_ds * dy_ds, 1.5f);
      float w_ff    = SWITCH_SPEED_MPS * kappa;

      float y_err   = y_ref - sw_y;
      float yaw_err = wrapAngle(yaw_ref - sw_yaw);

      target_v = SWITCH_SPEED_MPS;
      target_w = constrain(w_ff + 2.5f * y_err + 2.2f * yaw_err, -1.0f, 1.0f);

      if ((sw_x >= SWITCH_LEN_M && fabsf(yaw_err) < 0.12f) || (sw_x >= SWITCH_LEN_M + 0.15f)) {
        target_lane = (switch_dir > 0.0f) ? -1 : 1;
        last_switch_x = odom_x;
        last_switch_y = odom_y;
        has_switched_once = true;
        obs_switch_count = 0;
        state = ST_FOLLOW;
      }
    }

    float ramp=constrain((millis()-runAt)/800.f,0.f,1.f);
    target_v*=ramp;target_w*=ramp;
    float v_R_des   = target_v + (target_w * WHEEL_SEPARATION * 0.5f);
    float v_L_des   = target_v - (target_w * WHEEL_SEPARATION * 0.5f);
    float rpm_R_des = constrain((v_R_des / WHEEL_CIRC) * 60.0f, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);
    float rpm_L_des = constrain((v_L_des / WHEEL_CIRC) * 60.0f, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);

    if (fabsf(rpm_R_des) < 0.5f && fabsf(rpm_L_des) < 0.5f) {
      integral_R = 0.0f; integral_L = 0.0f;
      pwm_R = 0; pwm_L = 0;
    } else {
      float err_R = rpm_R_des - rpmR;
      float err_L = rpm_L_des - rpmL;
      integral_R = constrain(integral_R + err_R * dt, -20.0f, 20.0f);
      integral_L = constrain(integral_L + err_L * dt, -20.0f, 20.0f);
      pwm_R = (int)((rpm_R_des / MAX_MOTOR_RPM) * 255.0f + Kp_motor * err_R + Ki_motor * integral_R);
      pwm_L = (int)((rpm_L_des / MAX_MOTOR_RPM) * 255.0f + Kp_motor * err_L + Ki_motor * integral_L);
    }

    // Bounded right-wheel trim during straight starts, fading over 1.5 s.
    if(state==ST_FOLLOW) pwm_R=lroundf(pwm_R*(1.f-.04f*max(0.f,1.f-(millis()-runAt)/1500.f)));
    pwm_L=constrain(pwm_L,-255,255); pwm_R=constrain(pwm_R,-255,255);
    driveMotors(pwm_L, pwm_R);
  }

  if (now - last_print_time >= 300) {
    last_print_time = now;
    Serial.printf("State:%d | Lane:%d | US:%.2fm | x:%.2f y:%.2f yaw:%.2f | Ticks R/L:%ld/%ld\n",
                  state, target_lane, us_dist_m, odom_x, odom_y, odom_yaw, total_ticks_R, total_ticks_L);
  }
}


