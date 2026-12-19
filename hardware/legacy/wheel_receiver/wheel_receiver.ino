// Arduino ESP32 example for a driver with independent forward PWM inputs.
// Set these to the actual motor driver's forward inputs. Configure its other
// direction, enable and standby signals as required by that driver's wiring.
#include <WiFi.h>
#include <WiFiUdp.h>

constexpr int leftForward = -1;
constexpr int rightForward = -1;
const char* ssid = "configure-locally";
const char* password = "configure-locally";
WiFiUDP udp;
unsigned long lastCommand;

void drive(int left, int right) {
  analogWrite(leftForward, left);
  analogWrite(rightForward, right);
}

void setup() {
  Serial.begin(115200);
  if (leftForward < 0 || rightForward < 0 || leftForward == rightForward) {
    Serial.println("Configure two distinct motor PWM pins first.");
    while (true) delay(1000);
  }
  pinMode(leftForward, OUTPUT);
  pinMode(rightForward, OUTPUT);
  drive(0, 0);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) delay(100);
  Serial.println(WiFi.localIP());
  udp.begin(4210);
}

void loop() {
  int length = udp.parsePacket();
  if (length == 2) {
    uint8_t wheels[2];
    if (udp.read(wheels, 2) == 2) {
      drive(wheels[0], wheels[1]);
      lastCommand = millis();
    }
  }
  if (WiFi.status() != WL_CONNECTED || millis() - lastCommand >= 300) {
    drive(0, 0);
  }
  delay(1);
}

