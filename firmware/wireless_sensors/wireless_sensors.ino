#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include "utility/quaternion.h"
#include <DFRobot_I2C_Multiplexer.h>
#include <WiFi101.h>

// Sampling frequency: 50 Hz (i.e. period = 1000/50 = 20 ms)
#define FREQ 100
// i2c mux address
#define TCA9548A_ADDRESS 0x70
#define SERIAL_DEBUG false

// ----------------------------------------------
// --------- Battery monitoring section ---------
// ----------------------------------------------

#define VBAT_PIN        A7          // hard-wired on the board
#define ADC_BITS        12          // Feather M0’s ADC is 0-4095
#define VREF            3.30f       // 3V3 rail = ADC reference
#define DIVIDER_RATIO   2.0f        // 100 k : 100 k = ÷2

float vbat() {
  uint16_t raw = analogRead(VBAT_PIN);
  return (raw * DIVIDER_RATIO * VREF) / (1 << ADC_BITS);
}

float lipoPercentTable(float v) {       // 5-point curve
  if (v >= 4.20f) return 100;
  if (v >= 4.00f) return  90 + (v - 4.00f) * 50.0f;   // 4.00-4.20
  if (v >= 3.80f) return  70 + (v - 3.80f) * 100.0f;  // 3.80-4.00
  if (v >= 3.60f) return  40 + (v - 3.60f) * 150.0f;  // 3.60-3.80
  if (v >= 3.30f) return  10 + (v - 3.30f) * 100.0f;  // 3.30-3.60
  return (v - 3.20f) * 100.0f;                        // 0-10 %
}

// ----------------------------------------------
// ----------- IMU handling section -------------
// ----------------------------------------------
uint16_t BNO055_SAMPLERATE_DELAY_MS = 1000 / FREQ;

// Create three BNO055 sensor objects (all on I2C address 0x28) but isolated by the mux:
//   IMU1 on mux port 0, IMU2 on port 2, IMU3 on port 4.
Adafruit_BNO055 bno1 = Adafruit_BNO055(1); // Torso IMU
Adafruit_BNO055 bno2 = Adafruit_BNO055(2); // Upper arm IMU
Adafruit_BNO055 bno3 = Adafruit_BNO055(3); // Wrist IMU

// Timing variables - for IMUs
uint32_t startTime = 0;
uint32_t previousMillisIMU = 0;
uint32_t lastIterationTime = 0; // to calculate delta between iterations
// Timing variables - for battery
uint32_t previousMillisBattery = 0;
const uint32_t batteryCheckInterval = 1000; // Check every 1000 ms (1 Hz)
// --- Global variables to store latest battery status
float currentBatteryVolts = 0.0f;
float currentBatteryPercent = 0;

// WiFi AP credentials for the transmitter
const char ap_ssid[] = "FeatherAP";
const char ap_pass[] = "password123";

// Create a TCP server on port 65432
WiFiServer server(65432);
// Global TCP client – persists once a client connects
WiFiClient tcpClient;

void tcaSelect(uint8_t i) {
  if (i > 7) return; // TCA9548A has only 8 channels (0-7)
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(1 << i); // Select the specific channel
  Wire.endTransmission();
}

// Struct to hold imu data to send via tcp to the receiving feather
struct __attribute__((packed)) IMUData {
    // uint32_t delta;  // Time delta in ms

    // Quaternion Data (IMU1, IMU2, IMU3)
    float qx_1, qy_1, qz_1, qw_1;
    float qx_2, qy_2, qz_2, qw_2;
    float qx_3, qy_3, qz_3, qw_3;

    // Euler Angles (IMU1, IMU2, IMU3)
    float eul_x1, eul_y1, eul_z1;
    float eul_x2, eul_y2, eul_z2;
    float eul_x3, eul_y3, eul_z3;

    // Calibration Data (IMU1, IMU2, IMU3)
    uint8_t sys1, gyr1, acc1, mag1;
    uint8_t sys2, gyr2, acc2, mag2;
    uint8_t sys3, gyr3, acc3, mag3;

    // Battery Status Data
    float batteryPercent;
};


void setup(void) {
  Serial.begin(115200);
  // while (!Serial) delay(10); se è commentato, basta accendere il feather e parte il main loop
  analogReadResolution(ADC_BITS); // for battery monitoring

  Serial.println("3-IMU Multiplexer + WiFi TCP Server");
  Serial.println("Quaternion, Euler Orientation & Calibration with Delta Time");

  Wire.begin();
  // Optionally adjust I2C clock if needed:
  // Wire.setClock(100000);
  Serial.println("Wire correctly initialized");

  // --- Initialize IMU1 (torso) on multiplexer port 6 ---
  tcaSelect(6); 
  // delay(20);
  if (!bno1.begin()) {
    Serial.println("Failed to initialize BNO055 at channel 6!");
    while (1);
  }
  bno1.setExtCrystalUse(false);
  Serial.println("imu1 - OK");

  // --- Initialize IMU2 (upper arm) on multiplexer port 2 ---
  tcaSelect(2); 
  // delay(20);
  if (!bno2.begin()) {
    Serial.println("Failed to initialize BNO055 at channel 2!");
    while (1);
  }
  bno2.setExtCrystalUse(false);
  Serial.println("imu2 - OK");

  // --- Initialize IMU3 (wrist) on multiplexer port 4 ---
  tcaSelect(4); 
  // delay(20);
  if (!bno3.begin()) {
    Serial.println("Failed to initialize BNO055 at channel 4!");
    while (1);
  }
  bno3.setExtCrystalUse(false);
  Serial.println("imu3 - OK");

  // Record start time
  startTime = millis();
  previousMillisIMU = millis();
  lastIterationTime = previousMillisIMU;
  previousMillisBattery = millis(); // Initialize battery timer too

  // --- WiFi Setup ---
  WiFi.setPins(8, 7, 4, 2);
  int status = WL_IDLE_STATUS;
  Serial.print("Starting AP: ");
  Serial.println(ap_ssid);
  while (status != WL_AP_LISTENING) {
    status = WiFi.beginAP(ap_ssid, ap_pass);
    Serial.print(".");
    delay(100);
  }
  Serial.println();
  Serial.print("AP IP address: ");
  IPAddress ip = WiFi.localIP();
  Serial.print(ip[0]); Serial.print(".");
  Serial.print(ip[1]); Serial.print(".");
  Serial.print(ip[2]); Serial.print(".");
  Serial.println(ip[3]);
  delay(100);

  // Start the TCP server
  server.begin();
  Serial.println("TCP server started on port 65432.");
}

void loop(void) {
  uint32_t currentMillis = millis();
  // --- Check Battery Status (runs at 1 Hz) ---
  if (currentMillis - previousMillisBattery >= batteryCheckInterval) {
    previousMillisBattery = currentMillis; // Reset the battery timer

    // Read and store battery status in global variables
    currentBatteryVolts = vbat();
    currentBatteryPercent = lipoPercentTable(currentBatteryVolts);
  }

  // --- Check if the sampling period has elapsed and sample IMUs (runs at FREQ: ie, 100 Hz) --- 
  if (currentMillis - previousMillisIMU >= BNO055_SAMPLERATE_DELAY_MS) {
    // Define struct where to put data to send out
    IMUData imuData;

    // Calculate delta time in ms between this iteration and the previous one
    uint32_t deltaTime = currentMillis - lastIterationTime;
    // imuData.delta = deltaTime;
    lastIterationTime = currentMillis;
    previousMillisIMU = currentMillis;
    
    // Compute elapsed time (in minutes) since start
    uint32_t elapsedMillis = currentMillis - startTime;
    float elapsedMinutes = elapsedMillis / 60000.0;

    // --- Read data from IMU1 on multiplexer port 6 ---
    tcaSelect(6);
    delay(1);  // small settling delay
    sensors_event_t orient1;
    bno1.getEvent(&orient1, Adafruit_BNO055::VECTOR_EULER);
    imu::Quaternion quat1 = bno1.getQuat();
    uint8_t sys1, gyr1, accel1, mag1;
    bno1.getCalibration(&imuData.sys1, &imuData.gyr1, &imuData.acc1, &imuData.mag1);
    imuData.qw_1 = quat1.w(); imuData.qx_1 = quat1.x();
    imuData.qy_1 = quat1.y(); imuData.qz_1 = quat1.z(); 
    imuData.eul_x1 = orient1.orientation.x;
    imuData.eul_y1 = orient1.orientation.y;
    imuData.eul_z1 = orient1.orientation.z;
    // --- Read data from IMU2 on multiplexer port 2 ---
    tcaSelect(2);
    delay(1);
    sensors_event_t orient2;
    bno2.getEvent(&orient2, Adafruit_BNO055::VECTOR_EULER);
    imu::Quaternion quat2 = bno2.getQuat();
    bno2.getCalibration(&imuData.sys2, &imuData.gyr2, &imuData.acc2, &imuData.mag2);
    imuData.qw_2 = quat2.w(); imuData.qx_2 = quat2.x();
    imuData.qy_2 = quat2.y(); imuData.qz_2 = quat2.z(); 
    imuData.eul_x2 = orient2.orientation.x;
    imuData.eul_y2 = orient2.orientation.y;
    imuData.eul_z2 = orient2.orientation.z;
    
    // --- Read data from IMU3 on multiplexer port 4 ---
    tcaSelect(4);
    delay(1);
    sensors_event_t orient3;
    bno3.getEvent(&orient3, Adafruit_BNO055::VECTOR_EULER);
    imu::Quaternion quat3 = bno3.getQuat();
    bno3.getCalibration(&imuData.sys3, &imuData.gyr3, &imuData.acc3, &imuData.mag3);
    imuData.qw_3 = quat3.w(); imuData.qx_3 = quat3.x();
    imuData.qy_3 = quat3.y(); imuData.qz_3 = quat3.z(); 
    imuData.eul_x3 = orient3.orientation.x;
    imuData.eul_y3 = orient3.orientation.y;
    imuData.eul_z3 = orient3.orientation.z;

    // --- Add latest battery status to the data packet ---
    imuData.batteryPercent = currentBatteryPercent;

    // --- TCP Server: Maintain persistent client connection ---
    // If there's no client, try to get one.
    if (!tcpClient.connected()) {
      tcpClient = server.available();
      if (tcpClient) {
        Serial.println("Client connected.");
      }
    }
    // If a client is connected, send the data string over TCP.
    if (tcpClient.connected()) {
      tcpClient.write((uint8_t*)&imuData, sizeof(IMUData));
    }

    if (SERIAL_DEBUG){
      Serial.print(imuData.batteryPercent);
      Serial.print("%  ");
      Serial.print(imuData.eul_x1);
      Serial.print(" ");
      Serial.print(imuData.eul_y1);
      Serial.print(" ");
      Serial.print(imuData.eul_z1);
      Serial.print(" ");

      Serial.print(imuData.eul_x2);
      Serial.print(" ");
      Serial.print(imuData.eul_y2);
      Serial.print(" ");
      Serial.print(imuData.eul_z2);
      Serial.print(" ");

      Serial.print(imuData.eul_x3);
      Serial.print(" ");
      Serial.print(imuData.eul_y3);
      Serial.print(" ");
      Serial.println(imuData.eul_z3);
  
    }
  }
}