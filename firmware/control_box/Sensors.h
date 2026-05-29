#ifndef Sensors_header
#define Sensors_header

#include <Wire.h>
#include "Definitions.h"
#include "MathFunctions.h"
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include "EMGFilters.h"
#include "Controls.h"
#include <math.h>
#include <WiFi101.h>

// -------------------- IMU -------------------- //

// // structs for saving calibration offsets - forse non lo uso proprio perà in caso è qui
// extern adafruit_bno055_offsets_t calibrationData1;
// extern adafruit_bno055_offsets_t calibrationData2;
// extern adafruit_bno055_offsets_t calibrationData3;

// Initialize tcpClient object to read data from the slave device
extern IPAddress serverIP;
extern const unsigned int serverPort;
extern WiFiClient tcpClient;
extern float imuBattery;
// IMU data struct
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
extern struct IMUData imuDataRX;


// IMU data struct that stores data locally and is used for kinematics estimation
struct imu_data{
  float x, y, z;
  int calibration_sys, calibration_gyr, calibration_acc, calibration_mag;
  float quat_w, quat_x, quat_y, quat_z;
  float gyr_x, gyr_y, gyr_z;
};
extern struct imu_data imu1;
extern struct imu_data imu2;
extern struct imu_data imu3;

// Struct storing all arm angles
struct arm_angles{
  float torso_fe, torso_inclination, torso_torsion, sEL, sAZ, sIR, eFE, fPS;
};
extern struct arm_angles arm_kinematics;
extern float q_torso[4];
extern float q_arm[4];
extern float q_forearm[4];
extern float R_torso[3][3], R_arm[3][3];
extern float torso_x[3], arm_x[3];
extern float vertical[3];
extern float dot;

extern bool flag_calibrate_torso, flag_calibrate_sAZ, flag_calibrate_sIR, flag_calibrate_ps;
// References for offsetting angles when calibration is performed
extern float torso_torsion_ref, sAZ_ref, sIR_ref, fPS_ref;
// Previous angles for unwrapping
extern float prev_sAZ, prev_fPS;
// Booleans to skip unwrapping when calibration is performed
extern bool skip_unwrap_shoulder, skip_unwrap_pronosupination;
// flag for arm side (changes sign of angle accordingly)
extern bool flag_left_arm;

// Previous angles for GC
extern float prev_sEL, prev_fPS;



// extern bool imu_switch; // switch between IMU1, IMU2 and IMU3 (faster than reading all at each iteration)


// -------------------- EMG -------------------- //
// EMG characteristic values
extern EMGFilters myFilter;  // filter
extern SAMPLE_FREQUENCY sampleRate;  // input frequency.
extern NOTCH_FREQUENCY humFreq;  // power supply frequency
extern int EMGbaseline; // zero to uncalibrate, if calibrated it zeroes values below EMGbaseline
extern float emg1_raw;
extern float emg1_flt;
extern float emg2_raw;
extern float emg2_flt;
extern float emg1_flt_old;
extern float emg2_flt_old;

// trigger 64+
extern bool trigger_otb;
extern int trigger_cnt;




// -------------------- Pressure -------------------- //
extern float pmeas1;
extern float pfilt_previous1;
extern float pfilt1;
extern float praw1;
extern float pmeas2;
extern float pfilt_previous2;
extern float pfilt2;
extern float praw2;
extern float pmeas_reservoir;// reservoir
extern float pfilt_reservoir_previous;
extern float pfilt_reservoir;
extern float praw_reservoir;

// -------------------- Buttons ----------------------- //
extern bool bt_inf;
extern bool bt_ven;
extern bool bt_swi;
extern uint32_t pressed_a_button;



// -------------------- Functions -------------------- //
// Roba nuova degli IMU nuovi
void initialize_arm_kinematics(void);
void receiveImuData(void);
void PrintIMUToSerial(void);
void compute_arm_kinematics(void);
void normalizeQuaternion(float &w, float &x, float &y, float &z);
void compute_relative_quaternion(float w_inv, float x_inv, float y_inv, float z_inv,
                                 float w_imu3, float x_imu3, float y_imu3, float z_imu3,
                                 float& w_rel, float& x_rel, float& y_rel, float& z_rel);
void quaternionToRotationMatrix(float q[4], float (&R)[3][3]);
float unwrap_angle(float prev, float current);
void normalize_vector(float v[3]);
void quaternionToEuler(float q[4], float &roll);



void GetEMGdata();
void GetPressure();
void GetButtons();

void triggerOtb();

#endif