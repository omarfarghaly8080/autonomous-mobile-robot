#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
struct Reading {float leftCm,rightCm; uint32_t received;};
QueueHandle_t latest;
const uint8_t camera[]={0x94,0xa9,0x90,0x0c,0x16,0x74};
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void receiveLane(const esp_now_recv_info_t *info,const uint8_t *bytes,int len){
  const uint8_t *sender=info->src_addr;
#else
void receiveLane(const uint8_t *sender,const uint8_t *bytes,int len){
#endif
  if(len!=8 || memcmp(sender,camera,6))return;
  float cm[2]; memcpy(cm,bytes,8);
  Reading value={cm[0],cm[1],millis()};
  xQueueOverwrite(latest,&value);
}
void setup(){
  Serial.begin(115200);
  latest=xQueueCreate(1,sizeof(Reading));
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  Serial.println(WiFi.macAddress());
  if(!latest || esp_wifi_set_channel(1,WIFI_SECOND_CHAN_NONE)!=ESP_OK ||
     esp_now_init()!=ESP_OK || esp_now_register_recv_cb(receiveLane)!=ESP_OK){
    Serial.println("Radio setup failed");delay(2000);ESP.restart();
  }
}
void loop(){
  Reading r;
  if(!xQueueReceive(latest,&r,pdMS_TO_TICKS(500)) || millis()-r.received>500)
    Serial.println("No fresh camera signal");
  else if(r.leftCm>0 && r.leftCm<35 && r.rightCm>0 && r.rightCm<35)
    Serial.printf("Left %.1f cm   Right %.1f cm\n",r.leftCm,r.rightCm);
  else Serial.println("No lane pair");
}
