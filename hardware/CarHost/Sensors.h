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
#include <Wire.h>
#include <math.h>

// ================= CONFIGURATION =================

#define SDA_PIN 21
#define SCL_PIN 22
#define IMU_ADDR 0x68

// IMU register addresses
#define REG_WHO_AM_I    0x75
#define REG_PWR_MGMT_1  0x6B
#define REG_PWR_MGMT_2  0x6C
#define REG_CONFIG      0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_SMPLRT_DIV  0x19
#define REG_GYRO_ZOUT_H 0x47

// Calibration settings
const int CALIBRATION_SAMPLES = 4000;
const float GYRO_SENSITIVITY = 131.0;
const float DEADZONE_DPS = 0.10;

const unsigned long SAMPLE_PERIOD_US = 10000;

// ================= VARIABLES =================

float gyroZoffset = 0.0;
float yawAngle = 0.0;
float gyroRate = 0.0;

unsigned long prevT = 0;

// ================= WRITE REGISTER =================

bool writeRegister(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

// ================= READ REGISTER =================

int readRegister(uint8_t reg) {

  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return -1;
  }

  if (Wire.requestFrom((uint8_t)IMU_ADDR,
                       (uint8_t)1) != 1) {
    return -1;
  }

  return Wire.read();
}

// ================= READ GYROSCOPE Z =================

bool readGyroZ(int16_t &gz) {

  Wire.beginTransmission(IMU_ADDR);
  Wire.write(REG_GYRO_ZOUT_H);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom((uint8_t)IMU_ADDR,
                       (uint8_t)2) != 2) {
    return false;
  }

  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();

  gz = (int16_t)(((uint16_t)highByte << 8) | lowByte);

  return true;
}

// ================= CALIBRATION =================

bool calibrateIMU() {

  double sumZ = 0;
  int validSamples = 0;

  Serial.println("Keep the IMU completely stationary.");
  Serial.println("Calibrating gyroscope...");

  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {

    int16_t rawZ;

    if (readGyroZ(rawZ)) {
      sumZ += rawZ;
      validSamples++;
    }

    if (i % 400 == 0) {
      Serial.print(".");
    }

    delay(2);
  }

  Serial.println();

  if (validSamples < CALIBRATION_SAMPLES * 0.95) {

    Serial.println("ERROR: Too many failed readings.");
    return false;
  }

  gyroZoffset = sumZ / validSamples;

  Serial.println("Calibration complete!");

  Serial.print("Valid samples: ");
  Serial.println(validSamples);

  Serial.print("Gyro Z Offset: ");
  Serial.println(gyroZoffset, 4);

  return true;
}

// ================= SETUP =================

bool initImu() {

  
  delay(2000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  Serial.println("============================");
  Serial.println("Direct Register IMU System");
  Serial.println("============================");

  // Read sensor identification
  int id = readRegister(REG_WHO_AM_I);

  if (id < 0) {
    Serial.println("ERROR: IMU not detected!");

    return false;
  }

  Serial.print("WHO_AM_I: 0x");
  Serial.println(id, HEX);

  if (id == 0x68) {
    Serial.println("MPU6050 compatible detected.");
  }
  else if (id == 0x70) {
    Serial.println("MPU6500 compatible detected.");
  }
  else {
    Serial.println("Unsupported sensor ID.");

    return false;
  }

  // Reset the IMU
  if (!writeRegister(REG_PWR_MGMT_1, 0x80)) {
    Serial.println("Reset failed.");

    return false;
  }

  delay(100);

  // Wake up and configure sensor
  bool configured =
      writeRegister(REG_PWR_MGMT_1, 0x01) &&
      writeRegister(REG_PWR_MGMT_2, 0x00) &&
      writeRegister(REG_GYRO_CONFIG, 0x00) &&
      writeRegister(REG_CONFIG, 0x03) &&
      writeRegister(REG_SMPLRT_DIV, 0x09);

  if (!configured) {

    Serial.println("IMU configuration failed!");

    return false;
  }

  Serial.println("IMU configured successfully.");
  Serial.println("Waiting for stabilization...");

  delay(5000);

return calibrateIMU(); }
Reading lanes={-1,-1,0};
bool radioOK=false, imuOK=false, gyroValid=false;
unsigned long packets=0;
const char* laneStatus(){
  if(!radioOK)return "radio error";
  if(!packets || millis()-lanes.received>500)return "no signal";
  if(!(lanes.leftCm>0 && lanes.leftCm<35 && lanes.rightCm>0 && lanes.rightCm<35))return "no pair";
  return "valid";
}
void updateSensors(){
  if(latest && xQueueReceive(latest,&lanes,0)) packets++;
  unsigned long now=micros();
  if(imuOK && now-prevT>=SAMPLE_PERIOD_US){
    float dt=(now-prevT)*1e-6f;
    prevT=now;
    int16_t z;
    bool wasValid=gyroValid;
    gyroValid=readGyroZ(z);
    if(gyroValid){
      gyroRate=(z-gyroZoffset)/GYRO_SENSITIVITY;
      if(fabsf(gyroRate)<DEADZONE_DPS)gyroRate=0;
      if(wasValid && dt<.1f) yawAngle+=gyroRate*dt;
    }
  }
  static uint32_t last=0;
  if(millis()-last>=500){
    last=millis();
    Serial.printf("CAM %s n=%lu L=%.2f R=%.2f cm IMU=%d yaw=%.2f\n",laneStatus(),packets,
      packets && last-lanes.received<=500?lanes.leftCm:-1,
      packets && last-lanes.received<=500?lanes.rightCm:-1,gyroValid,yawAngle);
  }
}
