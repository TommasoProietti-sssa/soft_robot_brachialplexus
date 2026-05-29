#include "IO.h"

// user input vars
String user_input;
int tmp, tmp1, tmp2, tmp3, tmp4, tmpR;
// SW safety variables
float max_pressure = 12;
// for GC controller calibration
int cnt_GC_parameters = 0;  // counter of received parameters
float GC_coeffs[6] = {0.0139, -0.2185, 2.878, 0, 0, 0};         // array to store 6 coefficients of GC controller
int gc_min_elev = 8;
float gt_thr_dir_ascending = 0.08;
float gt_thr_dir_descending = 0.2;
float max_press_calib = 12;
// bool gc_calibrating = false;       // set when GC calibration taking place, cleared when finished (to signal calibration end to GUI)
// elbow control parameters
float elbow_thr_dir = 0.1;  // threshold for detection of elbow flex-extension direction
// toggle to facilitate rom off/on tests: it's used inside endurance mode (s.t. shoulder is controlled in angle and elbow in pressure)
bool perform_rom_repetition = true;


// data packet structure
// --------------------- //
// 0: 4 bytes  uint32_t  time
// 1: 4 bytes  uint32_t  delta-time
// 2: 4 byte  float      torso_fe
// 3: 4 bytes float      torso_torsion
// 4: 4 bytes float      sEL (shoulder elevation)
// 5: 4 bytes float     bend_angle                              eFE!
// 6: 4 bytes float     pronosupi                               fPS
// 7: 4 bytes float     praw1
// 8: 4 bytes float     praw2
// 9: 4 bytes float     pmeas2
// 10: 4 bytes float     pmeas1
// 11: 4 bytes float     pref1
// 12: 4 bytes float     perr_th
// 13: 4 byte  int       digitalRead(PUMP1)
// 14: 4 byte  int       digitalRead(PUMP2)
// 15: 4 byte  int       digitalRead(VALVE1_IN)
// 16: 4 byte  int       current_cycle
// 17: 4 byte  int       needed_cycles
// 18: 4 byte  int       system_state[0]
// 19: 4 byte  int       control_mode
// 20: 4 bytes float     angle_thcontrol
// 21: 4 bytes float     pref_thcontrol
// 22: 4 bytes float     ft_pref
// 23: 4 bytes int       ft_duration
// 24: 4 byte  int       digitalRead(VALVE1_EX)
// 25: 4 byte  int       digitalRead(VALVE2_IN)
// 26: 4 byte  int       digitalRead(VALVE2_EX)
// 27: 4 byte  int       system_state[1]
// 28: 1 byte  bool      gc_calibrating
// 29: 4 bytes float     pmeas_reservoir
// 30: 1 byte  bool      PS_switch
// 31: 1 byte  bool      trigger_otb
// 32: 4 byte  float     IMU1_quat_w  // IMUs quaternions
// 33: 4 byte  float     IMU1_quat_x
// 34: 4 byte  float     IMU1_quat_y
// 35: 4 byte  float     IMU1_quat_z
// 36: 4 byte  float     IMU2_quat_w
// 37: 4 byte  float     IMU2_quat_x
// 38: 4 byte  float     IMU2_quat_y
// 39: 4 byte  float     IMU2_quat_z
// 40: 4 byte  float     IMU3_quat_w
// 41: 4 byte  float     IMU3_quat_x
// 42: 4 byte  float     IMU3_quat_y
// 43: 4 byte  float     IMU3_quat_z
// 44: 4 byte  int     IMU1_calibration_sys // IMUs calibration states
// 45: 4 byte  int     IMU1_calibration_gyr
// 46: 4 byte  int     IMU1_calibration_acc
// 47: 4 byte  int     IMU1_calibration_mag
// 48: 4 byte  int     IMU2_calibration_sys
// 49: 4 byte  int     IMU2_calibration_gyr
// 50: 4 byte  int     IMU2_calibration_acc
// 51: 4 byte  int     IMU2_calibration_mag
// 52: 4 byte  int     IMU3_calibration_sys
// 53: 4 byte  int     IMU3_calibration_gyr
// 54: 4 byte  int     IMU3_calibration_acc
// 55: 4 byte  int     IMU3_calibration_mag
// 56: 4 bytes float   sAZ (shoulder azimuth)
// 57: 4 bytes float   sIR (shoulder internal-external rotation)
// 58: 4 bytes float   IMU Battery (%)

// --------------------- //
// total: 227 bytes
// https://docs.python.org/3/library/struct.html
void Print2Serial_binary(){
  Serial.write(SERIAL_HEADER);
  Serial.write((byte *)&current_time, sizeof(current_time)); 
  Serial.write((byte *)&delta, sizeof(delta));                // questo si può levare tanto lo calcoli dal timestamp sopra (current_time) ••• levalo dall'interfaccia
  Serial.write((byte *)&arm_kinematics.torso_fe, sizeof(arm_kinematics.torso_fe));
  Serial.write((byte *)&arm_kinematics.torso_torsion, sizeof(arm_kinematics.torso_torsion));
  Serial.write((byte *)&arm_kinematics.sEL, sizeof(arm_kinematics.sEL));
  Serial.write((byte *)&arm_kinematics.eFE, sizeof(arm_kinematics.eFE));
  Serial.write((byte *)&arm_kinematics.fPS, sizeof(arm_kinematics.fPS));
  Serial.write((byte *)&praw1, sizeof(praw1));
  Serial.write((byte *)&praw2, sizeof(praw2));
  Serial.write((byte *)&pmeas2, sizeof(pmeas2));
  Serial.write((byte *)&pmeas1, sizeof(pmeas1));
  Serial.write((byte *)&pref1, sizeof(pref1));
  Serial.write((byte *)&perr_th, sizeof(perr_th));
  int tmp1 = digitalRead(PUMP1);
  int tmp2 = digitalRead(PUMP2);
  int tmp3 = digitalRead(VALVE1_IN);
  Serial.write((byte *)&tmp1, sizeof(tmp1));
  Serial.write((byte *)&tmp2, sizeof(tmp2));
  Serial.write((byte *)&tmp3, sizeof(tmp3));
  Serial.write((byte *)&ft_current_cycle, sizeof(ft_current_cycle));
  Serial.write((byte *)&ft_needed_cycles, sizeof(ft_needed_cycles));
  Serial.write((byte *)&system_state[0], sizeof(system_state[0]));
  Serial.write((byte *)&control_mode, sizeof(control_mode));
  Serial.write((byte *)&angle_thcontrol, sizeof(angle_thcontrol));
  Serial.write((byte *)&pref_thcontrol, sizeof(pref_thcontrol));
  Serial.write((byte *)&ft_pref, sizeof(ft_pref));
  Serial.write((byte *)&ft_duration, sizeof(ft_duration));
  int tmp4 = digitalRead(VALVE1_EX);
  int tmp5 = digitalRead(VALVE2_IN);
  int tmp6 = digitalRead(VALVE2_EX);
  Serial.write((byte *)&tmp4, sizeof(tmp4));
  Serial.write((byte *)&tmp5, sizeof(tmp5));
  Serial.write((byte *)&tmp6, sizeof(tmp6));
  Serial.write((byte *)&system_state[1], sizeof(system_state[1]));
  Serial.write((byte *)&gc_calibrating, sizeof(gc_calibrating));
  Serial.write((byte *)&pmeas_reservoir, sizeof(pmeas_reservoir));
  Serial.write((byte *)&PS_switch, sizeof(PS_switch));
  Serial.write((byte *)&trigger_otb, sizeof(trigger_otb));
  
  // Send raw quaternion data from each imu (w,x,y,z format)
  Serial.write((byte *)&imu1.quat_w, sizeof(imu1.quat_w));
  Serial.write((byte *)&imu1.quat_x, sizeof(imu1.quat_x));
  Serial.write((byte *)&imu1.quat_y, sizeof(imu1.quat_y));
  Serial.write((byte *)&imu1.quat_z, sizeof(imu1.quat_z));
  Serial.write((byte *)&imu2.quat_w, sizeof(imu2.quat_w));
  Serial.write((byte *)&imu2.quat_x, sizeof(imu2.quat_x));
  Serial.write((byte *)&imu2.quat_y, sizeof(imu2.quat_y));
  Serial.write((byte *)&imu2.quat_z, sizeof(imu2.quat_z));
  Serial.write((byte *)&imu3.quat_w, sizeof(imu3.quat_w));
  Serial.write((byte *)&imu3.quat_x, sizeof(imu3.quat_x));
  Serial.write((byte *)&imu3.quat_y, sizeof(imu3.quat_y));
  Serial.write((byte *)&imu3.quat_z, sizeof(imu3.quat_z));

  // IMU calibration states
  Serial.write((byte *)&imu1.calibration_sys, sizeof(imu1.calibration_sys));
  Serial.write((byte *)&imu1.calibration_gyr, sizeof(imu1.calibration_gyr));
  Serial.write((byte *)&imu1.calibration_acc, sizeof(imu1.calibration_acc));
  Serial.write((byte *)&imu1.calibration_mag, sizeof(imu1.calibration_mag));
  Serial.write((byte *)&imu2.calibration_sys, sizeof(imu2.calibration_sys));
  Serial.write((byte *)&imu2.calibration_gyr, sizeof(imu2.calibration_gyr));
  Serial.write((byte *)&imu2.calibration_acc, sizeof(imu2.calibration_acc));
  Serial.write((byte *)&imu2.calibration_mag, sizeof(imu2.calibration_mag));
  Serial.write((byte *)&imu3.calibration_sys, sizeof(imu3.calibration_sys));
  Serial.write((byte *)&imu3.calibration_gyr, sizeof(imu3.calibration_gyr));
  Serial.write((byte *)&imu3.calibration_acc, sizeof(imu3.calibration_acc));
  Serial.write((byte *)&imu3.calibration_mag, sizeof(imu3.calibration_mag));

  // Send also other kinematics
  Serial.write((byte *)&arm_kinematics.sAZ, sizeof(arm_kinematics.sAZ)); // will need to rearrange for readability together with the other kinematics
  Serial.write((byte *)&arm_kinematics.sIR, sizeof(arm_kinematics.sIR));

  // Send IMU Battery percentage
  Serial.write((byte *)&imuBattery, sizeof(imuBattery));
  
  Serial.write(SERIAL_FOOTER);
}

void UserInput(){
  if(Serial.available()){
    // read user input and make integer out of it
    user_input = Serial.readStringUntil(*(int32_t*)"\r\n");  // \r\n "passo e chiudo"
    tmp = user_input.toInt();
    tmp1 = user_input.charAt(0) - '0'; // first digit
    tmp2 = user_input.charAt(1) - '0'; // second digit
    tmp3 = user_input.charAt(2) - '0'; // third digit
    tmp4 = user_input.charAt(3) - '0'; // forth digit
    tmpR = tmp - 1000*tmp1; // rest of number

    switch (tmp1) {
      case 0: // SW reset
        switch (tmp2) {
          case 0:
            flag_control = false;
            counter_idle = 0;
            control_mode = 0;
            // reset GC calibration variables
            gc_calibrating = false;   
            first_gc_calibration_cycle = true;
            // reset automatic controls flags
            sinergy_out_mode = false;
            sinergy_in_mode = false;
            break;
          case 1:
            // Calibrate kinematics angles
            switch(tmp4){
              case 0: // "0100"
                flag_calibrate_torso = true;
                flag_calibrate_sAZ = true;
                flag_calibrate_ps = true;
                break;
              case 1: // "0101" - calibrate sIR angle (pose with arm horizontal, straight, wrist neutral)
                flag_calibrate_sIR = true;
                break;
              case 2: // "0102" - left arm
                flag_left_arm = true;
                break;
              case 3: // "0103" - right arm
                flag_left_arm = false;
                break;
            }
            break;
        }
      break;
      case 1: // manual control
        counter_idle = 0;
        control_mode = 1;
        switch (tmpR) {
          case 1:
            system_state[0] = INFLATING;
            break;
          case 2:
            system_state[0] = VENTING;
            break;
          case 3:
            system_state[0] = SEALING;
            break;
          case 4:
            system_state[1] = INFLATING;
            break;
          case 5:
            system_state[1] = VENTING;
            break;
          case 6:
            system_state[1] = SEALING;
            break;
        }
        break;
      case 2: // automatic controls
        counter_idle = 0;
        flag_control = !flag_control;
        switch (tmp4) {
          case 0: // endurance test mode
            control_mode = 9*(int)flag_control;
            if(control_mode==9){pref1_endurance = max_press_calib; pref2=max_pressure_elbow;}
            else{pref2 = 0; shoulder_angle_endurance = 0;}  // turn off mode
            break;
          case 1: // pressure setpoint
            control_mode = 2*(int)flag_control;
            if(control_mode==2){pref1=pref_automatic_control1; pref2=pref_automatic_control2;}
            break;
          case 2: // fatigue test
            control_mode = 3*(int)flag_control; 
            if(control_mode==3){ft_current_cycle = 0; ft_counter = millis();}
            break;
          case 3:                                                                                                 // threshold control - eliminato, non me ne faccio niente ••                
            // rimasto vuoto, si può liberare o usare
            break;
          case 4: // gravity compensation control
            control_mode = 5*(int)flag_control;
            sinergy_out_mode = true;
            sinergy_in_mode = false;
            break;
          case 5: // GC calibration
            control_mode = 7*(int)flag_control;
            gc_calibrating = true;
            break;
          case 6: // sinergy out (shoulder+extension)
            switch(tmp3) {
              case 0:
                control_mode = 5;
                sinergy_out_mode = true;
                sinergy_in_mode = false;
                elbow_switch = false;
                break;
              case 1:
                flag_control = true;
                // toggle finish movement for the ROM task (endurance mode + this switch to set pref2 = 0 and then start movement again)
                if (control_mode == 9){
                  perform_rom_repetition = false;
                  pref2=max_pressure_elbow*(int)perform_rom_repetition;
                }
                else{
                  control_mode = 5; // scommentato ora, controlla queste due righe. dovrebbero prevenire che il gc resti fermo tra un "finish movement" e uno "start again"
                  elbow_switch = true;  // qui deve essere true altrimenti premi "finish movement" ma se elbow_switch = false è di nuovo pronto per un nuovo trigger prima di premere il pulsante "start again"
                  system_state[1] = VENTING;
                  pref2 = 0;
                  elbow_dir = 0;
                }
                break;
              case 2:
                flag_control = true;
                // toggle start movement for the ROM task (endurance mode + this switch to set pref2 = 0 and then start movement again)
                if (control_mode == 9){
                  perform_rom_repetition = true;
                  pref2=max_pressure_elbow*(int)perform_rom_repetition;
                }
                else{
                  elbow_switch = false;
                  system_state[1] = VENTING;
                  elbow_dir = 0;
                  elbow_prev_dir = 0; 
                  elbow_counter = 0;
                }
                break;
            }
            break;
          case 7: // sinergy in (shoulder+flexion)
            control_mode = 5;
            sinergy_out_mode = false;
            sinergy_in_mode = true;
            elbow_switch = false;
            break;
          case 8: // Target-hitting task, triggered control
            control_mode = 8*(int)flag_control;
            switch(tmp3) {
              // only 1 direction: pronations/supination
              case 0:
                single_targetHitting_task = true;
                break;
              // contron both directions - pronation AND supination
              case 1:
                single_targetHitting_task = false;
                break;
            }
            break;
          case 9: // Target-hitting task, triggered control - clear the PS_switch toggle to require new user movement
            int opposite_actuator_idx = (bool)tmp2 ? 0 : 1;
            switch (tmp3){
              case 0:
                PS_switch = false;
                system_state[0] = VENTING;
                system_state[1] = VENTING;
                break;
              case 1:
                system_state[tmp2] = INFLATING;
                system_state[opposite_actuator_idx] = VENTING;
                break;
              case 2:
                PS_switch = false;
                system_state[tmp2] = VENTING;
                system_state[opposite_actuator_idx] = VENTING;
                break;
              case 3:
                PS_switch = false;
                system_state[tmp2] = SEALING;
                system_state[opposite_actuator_idx] = VENTING;
                break;
            }
            break;
        }
        break;
      case 3: // set reference pressure
        switch (tmp2){
          case 0:
            pref_automatic_control1 = tmpR;
            break;
          case 1:
            pref_thcontrol = tmpR-100;
            break;
          case 2:
            ft_pref = tmpR-200;
            break;
          case 3:
            reservoir_pref = tmpR-300;
            break;
          case 4:
            max_pressure_elbow = tmpR-400;
            break;
          case 5:
            max_pressure_ps = tmpR - 500;
            break;
          case 6:
            pref_automatic_control2 = tmpR - 600;
            break;
        }
        break;
      case 4: // set error/angle threshold
        switch (tmp2){
          case 0:
            perr_th = tmpR/10.0;
            break;
          case 1:
            angle_thcontrol = tmpR-100; // cancellarla, lascia spazio ••
            break;
          case 2:
            ft_needed_cycles = tmpR-200;
            break;
          case 3:
            shoulder_angle_endurance = tmpR-300;
            break;
        }
        break;
      case 5: // various parameters •• ci sono spazi vuoti (5100, 5700 per i flag di vecchi imu e flex sensor)
        switch (tmp2) {
          case 2: // emg baseline
            EMGbaseline = tmpR-200;
            break;
          case 3: // minimum elevation for GC controller
            gc_min_elev = tmpR-300;
            break;
          case 4: // maximum pressure allowed during GC calibration
            max_press_calib = tmpR-400;
            break;
          case 5: // threshold for movement direction detection in GC controller - ASCENDING
            gt_thr_dir_ascending = (tmpR-500)/100.0; 
            break;
          case 6: // overall maximum pressure allowed
            max_pressure = tmpR-600;
            break;
          case 7: // threshold for movement direction detection in GC controller - DESCENDING
            gt_thr_dir_descending = (tmpR-700)/100.0; 
            break;
          case 8: // threshold for movement direction detection in elbow (flex-extension)
            elbow_thr_dir = (tmpR-800)/100.0;
            break;
          case 9:
            PS_thr_dir = (tmpR-900)/100.0;
            break;
        }
        break;
      case 6: // set fatigue test duration
        ft_duration = tmpR*100; // already times 10 in gui.py
        break;
      case 7: // receive calibration parameters for GC controller (pt.1, module)
        GC_coeffs[cnt_GC_parameters] = tmpR;
        cnt_GC_parameters += 1;
        break;
      case 8: // receive calibration parameters for GC controller (pt.1, sign, exponent)
        switch (tmp2){
          case 1: // negative sign
            GC_coeffs[cnt_GC_parameters-1] = -GC_coeffs[cnt_GC_parameters-1];
            break;
            }
        // switch (tmp4){ commentato 20240408
        //   case 3:
        //     GC_coeffs[cnt_GC_parameters-1] = GC_coeffs[cnt_GC_parameters-1]/1000.0;
        //     break;
        //   }
        GC_coeffs[cnt_GC_parameters-1] = GC_coeffs[cnt_GC_parameters-1]/pow(10,tmp4);
        if (cnt_GC_parameters == 6) {cnt_GC_parameters=0;}  // reset counter
        break;
      case 9:
        trigger_otb = true;
        digitalWrite(TRIGGER_OTB, HIGH);
        trigger_cnt = 1;
        break;
      default:
        break;
    }
  }
  else{
    user_input = "";
  }
}