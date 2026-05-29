#include "Sensors.h"
#include "utility/quaternion.h"

// Pressure sensor
float pmeas1 = 0;
float pfilt_previous1 = 0;
float pfilt1 = 0;
float praw1 = 0;

float pmeas2 = 0;
float pfilt_previous2 = 0;
float pfilt2 = 0;
float praw2 = 0;

float pmeas_reservoir = 0; // reservoir
float pfilt_reservoir_previous = 0;
float pfilt_reservoir = 0;
float praw_reservoir = 0;


// IMU 
// // structs for saving calibration offsets
// adafruit_bno055_offsets_t calibrationData1;
// adafruit_bno055_offsets_t calibrationData2;
// adafruit_bno055_offsets_t calibrationData3;

// Initialize tcpClient object to read data from the slave device
// The transmitter's TCP server is running on port 65432 at IP 192.168.4.1
IPAddress serverIP(192, 168, 1, 1);
const unsigned int serverPort = 65432;
WiFiClient tcpClient;
float imuBattery = 0;
// Struct that stores the raw euler/quat/calibration data from the slave feather
IMUData imuDataRX;
// Struct that stores the data which is used to compute the kinematics on the feather
imu_data imu1, imu2, imu3;
arm_angles arm_kinematics;

float q_torso[4];
float q_arm[4];
float q_forearm[4];
float R_torso[3][3], R_arm[3][3], R_forearm[3][3], R_rel[3][3];
float torso_x[3], arm_x[3], forearm_x[3];
float vertical[3] = {0.0, 0.0, 1.0};
float dot;
// flags for calibration
bool flag_calibrate_torso = false;
bool flag_calibrate_sAZ = false;
bool flag_calibrate_sIR = false;
bool flag_calibrate_ps = false;
// References for offsets
float torso_torsion_ref = 0;
float sAZ_ref = 0;
float sIR_ref = 0;
float fPS_ref = 0;
// Previous angles for unwrapping
float prev_sAZ = 0;
float prev_fPS = 0;
// Booleans to skip unwrapping when calibration is performed
bool skip_unwrap_shoulder = false;
bool skip_unwrap_pronosupination = false;
// flag for arm side (changes sign of angle accordingly)
bool flag_left_arm = false;

// Previous angles for GC
float prev_sEL;


// EMG 
int EMGbaseline = 0; 
EMGFilters emg_filter;
SAMPLE_FREQUENCY sampleRate = SAMPLE_FREQ_1000HZ; 
NOTCH_FREQUENCY humFreq = NOTCH_FREQ_50HZ; 
float emg1_raw = 0;
float emg1_flt = 0;
float emg2_raw = 0;
float emg2_flt = 0;
float emg1_flt_old = 0;
float emg2_flt_old = 0;

// trigger otb 64+
bool trigger_otb = false;
int trigger_cnt = 1;


// Buttons
bool bt_inf = false;
bool bt_ven = false;
bool bt_swi = false;
uint32_t pressed_a_button = 0;


void initialize_arm_kinematics(void){
  arm_kinematics.torso_fe           = 0;
  arm_kinematics.torso_inclination  = 0;
  arm_kinematics.torso_torsion      = 0;
  arm_kinematics.sEL                = 0;
  arm_kinematics.sAZ                = 0;
  arm_kinematics.sIR                = 0;
  arm_kinematics.eFE                = 0;
  arm_kinematics.fPS                = 0;
}

void receiveImuData(void) {
  if (tcpClient.available() >= sizeof(IMUData)){
    tcpClient.read((uint8_t*)&imuDataRX, sizeof(IMUData));

    // Save data inside the proper struct
    imu1.x                = imuDataRX.eul_x1;
    imu1.y                = imuDataRX.eul_y1;
    imu1.quat_w           = imuDataRX.qw_1;
    imu1.quat_x           = imuDataRX.qx_1;
    imu1.quat_y           = imuDataRX.qy_1;
    imu1.quat_z           = imuDataRX.qz_1;
    imu1.calibration_sys  = imuDataRX.sys1;
    imu1.calibration_gyr  = imuDataRX.gyr1;
    imu1.calibration_acc  = imuDataRX.acc1;
    imu1.calibration_mag  = imuDataRX.mag1;

    imu2.z                = imuDataRX.eul_z2;
    imu2.quat_w           = imuDataRX.qw_2;
    imu2.quat_x           = imuDataRX.qx_2;
    imu2.quat_y           = imuDataRX.qy_2;
    imu2.quat_z           = imuDataRX.qz_2;
    imu2.calibration_sys  = imuDataRX.sys2;
    imu2.calibration_gyr  = imuDataRX.gyr2;
    imu2.calibration_acc  = imuDataRX.acc2;
    imu2.calibration_mag  = imuDataRX.mag2;

    imu3.quat_w           = imuDataRX.qw_3;
    imu3.quat_x           = imuDataRX.qx_3;
    imu3.quat_y           = imuDataRX.qy_3;
    imu3.quat_z           = imuDataRX.qz_3;
    imu3.calibration_sys  = imuDataRX.sys3;
    imu3.calibration_gyr  = imuDataRX.gyr3;
    imu3.calibration_acc  = imuDataRX.acc3;
    imu3.calibration_mag  = imuDataRX.mag3;

    // also take imuBattery as a percentage
    imuBattery            = imuDataRX.batteryPercent;
  }

  if(!tcpClient.connected()){
    // Serial.println("TCP connection lost. Attempting to reconnect...");
    tcpClient.stop();
    while (!tcpClient.connect(serverIP, serverPort)) {
      // Serial.println("Reconnection failed, retrying...");
      delay(100);
    }
    // Serial.println("Reconnected to TCP server.");
  }
}

void PrintIMUToSerial(void){
  // Print data for debug
  Serial.print(imu1.x);
  Serial.print(" ");
  Serial.print(imu1.y);
  Serial.print(" ");
  Serial.print(imu1.quat_w);
  Serial.print(" ");
  Serial.print(imu1.quat_x);
  Serial.print(" ");
  Serial.print(imu1.quat_y);
  Serial.print(" ");
  Serial.print(imu1.quat_z);
  Serial.print(" ");
  Serial.print(imu1.calibration_sys);
  Serial.print(" ");
  Serial.print(imu1.calibration_gyr);
  Serial.print(" ");
  Serial.print(imu1.calibration_acc);
  Serial.print(" ");
  Serial.print(imu1.calibration_mag);
  Serial.print(" | ");

  Serial.print(imu2.z);
  Serial.print(" ");
  Serial.print(imu2.quat_w);
  Serial.print(" ");
  Serial.print(imu2.quat_x);
  Serial.print(" ");
  Serial.print(imu2.quat_y);
  Serial.print(" ");
  Serial.print(imu2.quat_z);
  Serial.print(" ");
  Serial.print(imu2.calibration_sys);
  Serial.print(" ");
  Serial.print(imu2.calibration_gyr);
  Serial.print(" ");
  Serial.print(imu2.calibration_acc);
  Serial.print(" ");
  Serial.print(imu2.calibration_mag);
  Serial.print(" | ");

  Serial.print(imu3.quat_w);
  Serial.print(" ");
  Serial.print(imu3.quat_x);
  Serial.print(" ");
  Serial.print(imu3.quat_y);
  Serial.print(" ");
  Serial.print(imu3.quat_z);
  Serial.print(" ");
  Serial.print(imu3.calibration_sys);
  Serial.print(" ");
  Serial.print(imu3.calibration_gyr);
  Serial.print(" ");
  Serial.print(imu3.calibration_acc);
  Serial.print(" ");
  Serial.print(imu3.calibration_mag);

  Serial.println();
}


void compute_arm_kinematics(void){
  q_torso[0]  = imu1.quat_w;
  q_torso[1]  = imu1.quat_x;
  q_torso[2]  = imu1.quat_y;
  q_torso[3]  = imu1.quat_z;
  q_arm[0]    = imu2.quat_w;
  q_arm[1]    = imu2.quat_x;
  q_arm[2]    = imu2.quat_y;
  q_arm[3]    = imu2.quat_z;
  q_forearm[0]= imu3.quat_w;
  q_forearm[1]= imu3.quat_x;
  q_forearm[2]= imu3.quat_y;
  q_forearm[3]= imu3.quat_z;

  // ------------------------------------------------------------- 
  // --------------------------- Torso ---------------------------
  // ------------------------------------------------------------- 
  arm_kinematics.torso_fe      = imu1.y + 90.0;
  // arm_kinematics.torso_inclination = 0; per adesso escluso
  arm_kinematics.torso_torsion = imu1.x;
  // routine per calibrare l'offset (deve arrivare un segnale dal pulsante via seriale!) - DA FARE 1
  if (flag_calibrate_torso) {
    torso_torsion_ref = arm_kinematics.torso_torsion;
    flag_calibrate_torso = false;
  }
  arm_kinematics.torso_torsion -= torso_torsion_ref;
  arm_kinematics.torso_torsion *= (flag_left_arm) ? 1: -1;

  // ------------------------------------------------------------- 
  // ------------------------- Shoulder --------------------------
  // -------------------------------------------------------------
  
  quaternionToRotationMatrix(q_torso, R_torso);
  quaternionToRotationMatrix(q_arm, R_arm);
  // Extract the x-axis (first column) from each rotation matrix.
  torso_x[0]  = R_torso[0][0];
  torso_x[1]  = R_torso[1][0];
  torso_x[2]  = R_torso[2][0];
  arm_x[0]    = R_arm[0][0];
  arm_x[1]    = R_arm[1][0];
  arm_x[2]    = R_arm[2][0];
  // Compute the dot product of the two x-axes.
  // dot = torso_x[0]*arm_x[0] + torso_x[1]*arm_x[1] + torso_x[2]*arm_x[2]; // this is working as expected: relative angle between torso-x and upper arm x, but depends too much on the orientation of the imu1 on the torso
  // this tries to compute the sEL angle relative to the vertical and not to the x axis of the torso imu1 
  dot = vertical[0]*arm_x[0] + vertical[1]*arm_x[1] + vertical[2]*arm_x[2];

  // Clip the dot product to the range [-1, 1] for numerical stability.
  if (dot > 1.0) dot = 1.0;
  if (dot < -1.0) dot = -1.0;
  // Update previous angle reading before updating it
  prev_sEL = arm_kinematics.sEL;
  // Calculate the elevation angle sEL (in radians) and then convert to degrees. - this is for the compensated version (acos(dot(x_torso, x_arm)))
  // arm_kinematics.sEL = acos(dot) * 180.0 / PI;
  // This is for the acos(dot(vertical, x_arm))
  arm_kinematics.sEL = -((acos(dot) * 180.0 / PI) - 180.0);

  // Compute the relative rotation matrix: R_rel = (R_torso)^T * R_arm.
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      R_rel[i][j] = 0;
      for (int k = 0; k < 3; k++) {
        // Note: R_torso^T[i][k] == R_torso[k][i]
        R_rel[i][j] += R_torso[k][i] * R_arm[k][j];
      }
    }
  }
  // Compute the azimuth angle using the appropriate elements of R_rel.
  arm_kinematics.sAZ = -(atan2(R_rel[2][1], R_rel[1][1])) * 180.0 / PI;
  // routine per calibrare l'offset (deve arrivare un segnale dal pulsante via seriale!) - DA FARE 2
  if (flag_calibrate_sAZ) {
    sAZ_ref = arm_kinematics.sAZ;
    flag_calibrate_sAZ = false;
    skip_unwrap_shoulder = true;
  }
  // unwrap shoulder AZ (do not if calibration happened the iter before)
  if (!skip_unwrap_shoulder) {
    arm_kinematics.sAZ = unwrap_angle(prev_sAZ, arm_kinematics.sAZ);
  } else {
    skip_unwrap_shoulder = false;
  }
  prev_sAZ = arm_kinematics.sAZ;
  // Correct for the stored reference offset.
  arm_kinematics.sAZ -= sAZ_ref;
  arm_kinematics.sAZ *= (flag_left_arm) ? -1: 1;

  // Compute the sIR angle over 20 deg of sEL to avoid discontinuities
  if (arm_kinematics.sEL > 20.0) {
      arm_kinematics.sIR = imu2.z;
      if (flag_calibrate_sIR) {
        sIR_ref = arm_kinematics.sIR;
        flag_calibrate_sIR = false;
      }
      // Correct for the stored reference offset.
      arm_kinematics.sIR -= sIR_ref;
      arm_kinematics.sIR *= (flag_left_arm) ? 1: -1;
  }
  else 
    arm_kinematics.sIR = 0;
  

  // ------------------------------------------------------------- 
  // --------------------------- Elbow ---------------------------
  // -------------------------------------------------------------
  quaternionToRotationMatrix(q_forearm, R_forearm);
  // Extract the x-axis (first column) from each rotation matrix.
  forearm_x[0]    = R_forearm[0][0];
  forearm_x[1]    = R_forearm[1][0];
  forearm_x[2]    = R_forearm[2][0];
  // Normalize the vectors
  normalize_vector(arm_x);
  normalize_vector(forearm_x);
  // Compute the dot product of the two x-axes.
  dot = arm_x[0]*forearm_x[0] + arm_x[1]*forearm_x[1] + arm_x[2]*forearm_x[2];
  // Clip the dot product to the range [-1, 1] for numerical stability.
  if (dot > 1.0) dot = 1.0;
  if (dot < -1.0) dot = -1.0;
  // Calculate the elevation angle sEL (in radians) and then convert to degrees.
  arm_kinematics.eFE = acos(dot) * 180.0 / PI;

  // ------------------------------------------------------------- 
  // -------------------------- Forearm --------------------------
  // -------------------------------------------------------------
  quaternionToEuler(q_forearm, arm_kinematics.fPS);
  // routine per calibrare l'offset (deve arrivare un segnale dal pulsante via seriale!) - DA FARE 3
  if (flag_calibrate_ps) {
    fPS_ref = arm_kinematics.fPS;
    flag_calibrate_ps = false;
    skip_unwrap_pronosupination = true;
  }
  // unwrap fPS (do not if calibration happened the iter before)
  if (!skip_unwrap_pronosupination) {
    arm_kinematics.fPS = unwrap_angle(prev_fPS, arm_kinematics.fPS);
  } else {
    skip_unwrap_pronosupination = false;
  }
  prev_fPS = arm_kinematics.fPS;
  // Correct for the stored reference offset.
  arm_kinematics.fPS -= fPS_ref;
  // adapt based on arm side
  arm_kinematics.fPS *= (flag_left_arm) ? 1: -1;

}

void normalizeQuaternion(float &w, float &x, float &y, float &z) {
  float norm = sqrt(w*w + x*x + y*y + z*z);
  if (norm > 0.0){
    w /= norm;
    x /= norm;
    y /= norm;
    z /= norm;
  }
}

// Function to compute the relative quaternion (IMU2^-1 * IMU3)
void compute_relative_quaternion(float w_inv, float x_inv, float y_inv, float z_inv,
                                 float w_imu3, float x_imu3, float y_imu3, float z_imu3,
                                 float& w_rel, float& x_rel, float& y_rel, float& z_rel) {
    w_rel = w_inv * w_imu3 - x_inv * x_imu3 - y_inv * y_imu3 - z_inv * z_imu3;
    x_rel = w_inv * x_imu3 + x_inv * w_imu3 + y_inv * z_imu3 - z_inv * y_imu3;
    y_rel = w_inv * y_imu3 - x_inv * z_imu3 + y_inv * w_imu3 + z_inv * x_imu3;
    z_rel = w_inv * z_imu3 + x_inv * y_imu3 - y_inv * x_imu3 + z_inv * w_imu3;
}

// Convert quaternion to rotation matrix
void quaternionToRotationMatrix(float q[4], float (&R)[3][3]){
  float qw = q[0], qx = q[1], qy = q[2], qz = q[3];
  R[0][0] = 1.0 - 2.0*(qy*qy + qz*qz);
  R[0][1] = 2.0*(qx*qy - qz*qw);
  R[0][2] = 2.0*(qx*qz + qy*qw);
  
  R[1][0] = 2.0*(qx*qy + qz*qw);
  R[1][1] = 1.0 - 2.0*(qx*qx + qz*qz);
  R[1][2] = 2.0*(qy*qz - qx*qw);
  
  R[2][0] = 2.0*(qx*qz - qy*qw);
  R[2][1] = 2.0*(qy*qz + qx*qw);
  R[2][2] = 1.0 - 2.0*(qx*qx + qy*qy);
}

float unwrap_angle(float prev, float current) {
  float diff = current - prev;
  if (diff > 180.0) {
    current -= 360.0;
  } else if (diff < -180.0) {
    current += 360.0;
  }
  return current;
}

void normalize_vector(float v[3]){
  float norm = sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
  if (norm > 0.0) {
    v[0] /= norm;
    v[1] /= norm;
    v[2] /= norm;
  }
}

// Function to convert quaternion to Euler angles
void quaternionToEuler(float q[4], float &roll) {
  float w = q[0];
  float x = q[1];
  float y = q[2];
  float z = q[3];

  float eul_x	= atan2(2.0 * (x * y + z * w), (pow(x,2) - pow(y,2) - pow(z,2) + pow(w,2)));
  float eul_y	= asin(-2.0 * (x * z - y * w) / (pow(x,2) + pow(y,2) + pow(z,2) + pow(w,2)));
  float eul_z	= atan2(2.0 * (y * z + x * w), (-pow(x,2) - pow(y,2) + pow(z,2) + pow(w,2)));

  // yaw 	= eul_x * 180.0 / PI;
  // pitch = - eul_y * 180.0 / PI;
  roll 	= - eul_z * 180.0 / PI;
}


void GetPressure(){
  praw1 = analogRead(PRESSURE_SENSOR1);
  praw2 = analogRead(PRESSURE_SENSOR2);
  praw_reservoir = analogRead(PRESSURE_SENSOR_RESERVOIR);

  praw1 = (praw1-OFFSET_P1)*GAIN_P1;
  if(praw1<0){praw1=0;}
  praw2 = (praw2-OFFSET_P2)*GAIN_P2;
  if(praw2<0){praw2=0;}
  praw_reservoir = (praw_reservoir-OFFSET_P3)*GAIN_P3;
  if(praw_reservoir<0){praw_reservoir=0;}

  pfilt1 = ALPHA_PRESSURE*praw1 + (1-ALPHA_PRESSURE)*pfilt_previous1;
  pfilt2 = ALPHA_PRESSURE*praw2 + (1-ALPHA_PRESSURE)*pfilt_previous2;
  pfilt_reservoir = ALPHA_PRESSURE*praw_reservoir + (1-ALPHA_PRESSURE)*pfilt_reservoir_previous;

  pfilt_previous1 = pfilt1;
  pmeas1 = pfilt1;
  pfilt_previous2 = pfilt2;
  pmeas2 = pfilt2;
  pfilt_reservoir_previous = pfilt_reservoir;
  pmeas_reservoir = pfilt_reservoir;
}

// void GetEMGdata(){
//   emg1_raw = analogRead(EMG1_OUTPUT_PIN); // attento qui perché per ora ho commentato la funzione e ho assegnato questo pin al bending sensor
//   emg2_raw = analogRead(EMG2_OUTPUT_PIN);
//   // filter processing
//   emg1_flt = emg_filter.update(emg1_raw,1); // anti-hum notch filter for 50HZ power line noise + lowpass filter at 150HZ + highpass filter at 20HZ
//   emg1_flt = sq(emg1_flt); // Get envelope by squaring the input
//   emg2_flt = emg_filter.update(emg2_raw,2); // anti-hum notch filter for 50HZ power line noise + lowpass filter at 150HZ + highpass filter at 20HZ
//   emg2_flt = sq(emg2_flt); // Get envelope by squaring the input
//   // exponential filtering
//   if(EMG_EXP_FILT){
//     emg1_flt = ALPHA_EMG*emg1_flt + (1-ALPHA_EMG)*emg1_flt_old;
//     emg1_flt_old = emg1_flt;
//     emg2_flt = ALPHA_EMG*emg2_flt + (1-ALPHA_EMG)*emg2_flt_old;
//     emg2_flt_old = emg2_flt;
//   }
//   // Any value below the `baseline` value will be treated as zero
//   if(emg1_flt < EMGbaseline){emg1_flt = 0;}
//   if(emg2_flt < EMGbaseline){emg2_flt = 0;}
// }





// void GetButtons(){ // per ora ho disconnesso i pin quindi non usarla
//   bt_inf = digitalRead(BUT_INF);
//   bt_ven = digitalRead(BUT_VEN);
//   bt_swi = digitalRead(SWITCH);
//   if(bt_inf || bt_ven) {
//     pressed_a_button = millis();
//     control_mode = 6;
//   }
//   else if (!bt_inf && !bt_ven){
//     if (millis() - pressed_a_button > 3*FREQ) {
//       control_mode = 0;
//     }
//   }
// }


void triggerOtb(){
  if (trigger_cnt >= 50) {
    trigger_otb = false;
    digitalWrite(TRIGGER_OTB, LOW);
    // Serial.println(digitalRead(TRIGGER_OTB));
  }
  trigger_cnt += 1;
}
