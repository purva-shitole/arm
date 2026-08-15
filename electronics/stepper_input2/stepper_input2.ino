#include <WiFi.h>
#include <WiFiUdp.h>
#include <TMCStepper.h>
#include <AccelStepper.h>

// --- 1. Wi-Fi & Network Configuration ---
const char* ssid     = "Galaxy M14 5G ADAD";
const char* password = "qpfa9jwck";
const char* host = "172.17.221.126";  // your PC's local IP
const uint16_t port = 5000;

WiFiClient client;
// --- 2. Motor & Driver Pins ---
#define EN_PIN 33
#define STEP_PIN 35
#define DIR_PIN 32

#define UART_TX 17
#define UART_RX 16


#define R_SENSE 0.11f

// --- 3. Object Initialization ---
HardwareSerial SERIAL_PORT(1);
AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
TMC2209Stepper driver(&SERIAL_PORT, R_SENSE, 0b00);

void setup() {
  Serial.begin(115200);
  
  // --- Hardware Pin Setup ---
  pinMode(EN_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW); // Enable driver

  // --- TMC2209 UART Setup ---
  SERIAL_PORT.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  driver.begin();
  driver.toff(4);
  driver.rms_current(1600);
  driver.microsteps(16);
  driver.en_spreadCycle(true);
  driver.intpol(false);
  driver.tbl(2);
  driver.hysteresis_end(10);
  driver.hysteresis_start(6);

  // StallGuard & CoolStep Configuration
  driver.SGTHRS(100);
  driver.TCOOLTHRS(0xFFFFF);
  driver.semin(5);
  driver.semax(2);
  driver.sedn(0b01);
  driver.seup(0b01);
  driver.seimin(1);

  // --- AccelStepper Setup ---
  stepper.setMaxSpeed(1000);
  stepper.setAcceleration(500);
  stepper.setCurrentPosition(0);

  // --- Wi-Fi Setup ---
 
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected");

  Serial.println("Connecting to PC server...");
  while (!client.connect(host, port)) {
    Serial.println("Connection failed, retrying...");
    delay(1000);
  }
  Serial.println("Connected to PC");
}

void loop() {
if (client.connected()){
 if (client.available()){
  String cmd=client.readStringUntil('\n');
  cmd.trim();  

  if (cmd.length()>0){
    long s=cmd.toInt();
    Serial.println(s);
    long steps=s*16;
    stepper.moveTo(steps);
    stepper.run();

    Serial.print("ESP32 received target: ");
    Serial.println(steps);
  }
}
}

}
