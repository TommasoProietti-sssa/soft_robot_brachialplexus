#include "Controls.h"

int control_mode = 0; 
bool flag_control = false;
// low-level control
int old_system_state[2] = {SEALING, SEALING};
int system_state[2] = {SEALING, SEALING};
// discharging valve
uint32_t counter_discharge = 0;
bool discharging = false;
// pressure setpoint mode
float pref_automatic_control1 = 0;
float pref_automatic_control2 = 0;
float pref = 0; // per ora è la variabile che uso di appoggio nel for dentro automaticpressurecontrol
float pref1 = 0;
float pref2 = 0;
float pmeas = 0;  // variable to store the sensed pressure from either act1 / act2 inside automaticpressurecontrol
float perr_th = 0.1;
float perr1 = 0;
float perr2 = 0;
bool flag_hysteresis1 = false;
bool flag_hysteresis2 = false;
// reservoir 
bool flag_hysteresis_reservoir = false;
float reservoir_pref = 10;
int old_reservoir_state = SEALING;
int reservoir_state = SEALING;
float perr_reservoir = 0;
// fatigue mode
int ft_current_cycle = 0;
int ft_needed_cycles = 2;
int ft_duration = 10*FREQ;
uint32_t ft_counter = 0;
float ft_pref = 10;
// idle control mode
int counter_idle = 0;
bool flag_idle_start = false;
// threshold control - levale dall'io e poi cancellale anche qui - poi leva entrambe le variabili
float angle_thcontrol = 0; // nono l'ho levata solo perché sennò non va più niente ma va cancellata anche dall'io
float pref_thcontrol = 0;
// gravity compensation
// float gc_a = 0.001; // pref = gc_a*elev^2 + gc_b*elev + gc_c
// float gc_b = 0.3;
// float gc_c = -10;
float gc_dir = 0;
float gc_prev_dir = 0;
float gc_alpha_dir = 0.1;
int gc_counter = 0;
int gc_counter_thr = 15;
bool gc_switch = false; // true if ascending, false if descending (based on gc_dir variable)
// gravity compensation calibration
float gc_calibration_max_angle = 90;  // maximum angle to reach while calibrating (vieni qui a cambiarlo oppure settalo dall'interfaccia)
uint32_t gc_calibrate_t0 = 0;   // take time instant when GC calibration starts
uint32_t gc_calibration_counter = 0;  // actual time elapsed while performing CG calibration
int gc_calibration_duration = 30*FREQ; // GC calibration cycle duration
bool first_gc_calibration_cycle = true;
bool gc_calibrating = false;
bool ascending_phase = true;
float threshold_to_use = 0;
// elbow flex-extension direction detection - riusali ma cambiagli l'input
float elbow_dir = 0;
float elbow_prev_dir = 0;
float elbow_alpha_dir = 0.1;
int elbow_counter = 0;
int elbow_counter_thr = 15;
bool elbow_switch = false;
float prev_eFE = 0;
// trigger-based ps target-hitting task
float PS_dir = 0;
float PS_prev_dir = 0;
float PS_alpha_dir = 0.1;
float PS_thr_dir = 0.08;
int PS_counter = 0;
int PS_counter_thr = 15;
bool PS_switch = false;
float max_pressure_ps = 10; // saturation pressure
bool single_targetHitting_task = true;
int opposite_actuator_idx = 0;
// endurance test - shoulder is controlled wrt angle, elbow is set to maximum pressure in calibration
float shoulder_angle_endurance = 0; // angle at which to keep the shoulder during the endurance task
float angle_err = 0;
float angle_err_th = 0.8;  // threshold for the error of the elev angle in endurance test mode
float pref1_endurance = 0;

// manual control from hardware buttons
bool both_buttons_pressed_onset = false;
bool buttons_released = false;
bool box_control_mode_on = false;
float buttons_time_delay = 0;
unsigned long both_button_pressed_t0 = 0;
// automatic controls (synergistic) 
bool sinergy_out_mode = false; // shoulder+extensor
bool sinergy_in_mode = false;  // shoulder+flexor
float max_pressure_elbow = 10; // per adesso è sia per estensore che per flessore, perché sono connessi sempre ad act2. in futuro andranno separati, e settati non manualmente ma stimati da una calibrazione ad-hoc




// --------- HIGH LEVEL CONTROLS --------- //

void AutomaticPressureControl(){
  // first actuator
  if(pref1 == 0){system_state[0] = VENTING;}// avoid problems with perr_th at pref1 = 0
  else{  
    if(pref1>max_pressure){pref1=max_pressure;}   // saturate pressure at maximum allowable pressure (also read from xlsx file)
    perr1=pmeas1-pref1;
    if(abs(perr1)>perr_th){
      if(perr1>0){system_state[0] = VENTING; flag_hysteresis1 = false;} // qua dovrebbe essere sealing, non venting
      else{system_state[0] = INFLATING; flag_hysteresis1 = true;}
    }
    else{
      if(flag_hysteresis1){system_state[0] = INFLATING;}
      else{system_state[0] = SEALING;}
    }
  }

  // second actuator
  if(pref2 == 0){system_state[1] = VENTING;} // avoid problems with perr_th at pref1 = 0
  else{
    if(pref2>max_pressure){pref2=max_pressure;}   // saturate pressure at maximum allowable pressure (also read from xlsx file)
    perr2=pmeas2-pref2;
    if(abs(perr2)>perr_th){
      if(perr2>0){system_state[1] = VENTING; flag_hysteresis2= false;}
      else{system_state[1] = INFLATING; flag_hysteresis2 = true;}
    }
    else{
      if(flag_hysteresis2){system_state[1] = INFLATING;}
      else{system_state[1] = SEALING;}
    }
  }

}


void FatigueTest(){
  if(ft_current_cycle<ft_needed_cycles){
    if((millis()-ft_counter) < 4*ft_duration){
      if((millis()-ft_counter)<ft_duration){pref1=0;} // pause
      else if((millis()-ft_counter)<(2*ft_duration)){pref1+=(ft_pref/ft_duration*5);} // inflate
      else if((millis()-ft_counter)<(3*ft_duration)){pref1=ft_pref;} // hold
      else{pref1-=(ft_pref/ft_duration*5);} // deflate
    }
    else{
      ft_counter = millis();
      ft_current_cycle = ft_current_cycle+1;
    }
  }
  else{control_mode = 0;flag_control=false;counter_idle = 0;} // go in idle control
}


void CalibrateGC(){
  if(first_gc_calibration_cycle){ // first cycle, set pref1 = 0
        pref1 = 0;
        first_gc_calibration_cycle = false;
  }
  else{
    if(ascending_phase){
      pref1 = max_press_calib;
      if(pmeas1>=pref1-3*perr_th){
        ascending_phase=false;
        gc_calibration_counter = 0;
      }
    }
    else{
      if(gc_calibration_counter<=3*FREQ){  // keep pref1 = 0 for 3 s
        gc_calibration_counter++;
        // Serial.println("conto");
        pref1 = max_press_calib;
      }
      else{
        pref1 = 0;
        if(pmeas1<=0.2){
          gc_calibrating = false;
          first_gc_calibration_cycle = true;
          ascending_phase = true;
          control_mode = 0;
          flag_control=false;
          counter_idle = 0;} // go in idle control}
        }
      }
  }
}

// void GravityCompensation(){ // basato sull'elevazione della spalla, sEL - versione funzionante, con una sola soglia
//   // --------------------------- detect direction based on angle ----------------------
//   // ----------------------------------- shoulder -------------------------------------
// 	gc_dir = (arm_kinematics.sEL - prev_sEL);
// 	gc_dir = (gc_alpha_dir * gc_dir) + (1.0 - gc_alpha_dir) * gc_prev_dir; // moving average 
// 	if(abs(gc_dir)>gt_thr_dir_ascending){ // change direction of FF based on threshold + hysteresis
// 		if(gc_counter<gc_counter_thr){gc_counter++;}
// 		else{
// 			if(gc_dir>0){gc_switch = true;}
// 			else{gc_switch = false;}
// 		}
// 	}
// 	else{gc_counter = 0;}
//   gc_prev_dir = gc_dir;
//   prev_sEL = arm_kinematics.sEL;
//   // compute FF - shoulder (+ elbow in reaching mode)
//   if(arm_kinematics.sEL>gc_min_elev){
//     if(gc_switch){    // ascending movement
//       pref1 = pow(arm_kinematics.sEL,2)*GC_coeffs[0] + arm_kinematics.sEL*GC_coeffs[1] + GC_coeffs[2];
//       }
//     else{pref1 = 0;}  // descending movement
//   }
//   else{pref1 = 0;}
//   // ------------------- elbow threshold detection --------------------------------
//   // ------------- elbow extension(sinergy_out)/flexion(sinergy_in) -----------------
//   if (sinergy_out_mode || sinergy_in_mode){
//     elbow_dir = (arm_kinematics.eFE - prev_eFE);
//     elbow_dir = (elbow_alpha_dir * elbow_dir) + (1.0 - elbow_alpha_dir) * elbow_prev_dir; // moving average
//     if (!elbow_switch){
//       if(abs(elbow_dir)>elbow_thr_dir){
//         if(elbow_counter<elbow_counter_thr){elbow_counter++;}
//         else{
//           if(sinergy_out_mode){
//             if(elbow_dir < 0){elbow_switch = true; pref2 = max_pressure_elbow;}  // extend elbow
//           }
//           else if (sinergy_in_mode){
//             if(elbow_dir > 0){elbow_switch = true; pref2 = max_pressure_elbow;}  // flex elbow
//           }
//         }
//       }
//       else{elbow_counter = 0;}
//     }
//     elbow_prev_dir = elbow_dir;
//     prev_eFE = arm_kinematics.eFE;
//   }
//   // if (pref1>max_press_calib){pref1=max_press_calib;}  // saturate shoulder actuator
//   // if (pref2>max_pressure_elbow){pref2=max_pressure_elbow;}  // saturate extension actuator
// }


void GravityCompensation(){ // versione di prova a due soglie, una in salita e una in discesa. se non va, scommenta la versione sopra.
  // se va, cancella la versione sopra per non fare confusione
  // --------------------------- detect direction based on angle ----------------------
  // ----------------------------------- shoulder -------------------------------------
	gc_dir = (arm_kinematics.sEL - prev_sEL);
	gc_dir = (gc_alpha_dir * gc_dir) + (1.0 - gc_alpha_dir) * gc_prev_dir; // moving average 

  // ----------------------------------------------------------------------------------
  // ---------------------------- PARTE NUOVA - DOPPIA SOGLIA -------------------------
  // ----------------------------------------------------------------------------------
  // Decide which threshold to use based on direction of movement - this is the additional step
  // It should aid in use of shoulder v2, by setting 2 different thresholds. otherwise after ascending
  // motion, the user cannot rest (which implies slight angle decrease, and it would be interpreted as
  // intention to deflate the arm).
  if (gc_switch) {    // Ascending movement
    threshold_to_use = gt_thr_dir_descending; // during ascending movement, i check if gc_dir overcomes the descending threshold (higher, harder) and if gc_dir it is negative
  }
  else {
    threshold_to_use = gt_thr_dir_ascending;  // during descending movement, i check if gc_dir overcomes the ascending threshold (lower, easier) and if gc_dir it is positive
  }

  // change direction of FF based on threshold + hysteresis
	if(abs(gc_dir) > threshold_to_use){ 
		if(gc_counter<gc_counter_thr){gc_counter++;}
		else{
			if(gc_dir>0){gc_switch = true;}
			else{gc_switch = false;}
		}
	}
	else{gc_counter = 0;}
  gc_prev_dir = gc_dir;
  prev_sEL = arm_kinematics.sEL;

  // compute FF - shoulder (+ elbow in reaching mode)
  if(arm_kinematics.sEL>gc_min_elev){
    if(gc_switch){    // ascending movement
      pref1 = pow(arm_kinematics.sEL,2)*GC_coeffs[0] + arm_kinematics.sEL*GC_coeffs[1] + GC_coeffs[2];
      }
    else{pref1 = 0;}  // descending movement
  }
  else{pref1 = 0;}

  // ------------------- elbow threshold detection --------------------------------
  // ------------- elbow extension(sinergy_out)/flexion(sinergy_in) -----------------
  if (sinergy_out_mode || sinergy_in_mode){
    elbow_dir = (arm_kinematics.eFE - prev_eFE);
    elbow_dir = (elbow_alpha_dir * elbow_dir) + (1.0 - elbow_alpha_dir) * elbow_prev_dir; // moving average
    if (!elbow_switch){
      if(abs(elbow_dir)>elbow_thr_dir){
        if(elbow_counter<elbow_counter_thr){elbow_counter++;}
        else{
          if(sinergy_out_mode){
            if(elbow_dir < 0){elbow_switch = true; pref2 = max_pressure_elbow;}  // extend elbow
          }
          else if (sinergy_in_mode){
            if(elbow_dir > 0){elbow_switch = true; pref2 = max_pressure_elbow;}  // flex elbow
          }
        }
      }
      else{elbow_counter = 0;}
    }
    elbow_prev_dir = elbow_dir;
    prev_eFE = arm_kinematics.eFE;
  }
  // if (pref1>max_press_calib){pref1=max_press_calib;}  // saturate shoulder actuator
  // if (pref2>max_pressure_elbow){pref2=max_pressure_elbow;}  // saturate extension actuator
}


// -- versione 2, con errore sulla soglia e isteresi, funziona 
void HandleReservoir(){
  perr_reservoir=pmeas_reservoir-reservoir_pref;
  if(abs(perr_reservoir)>perr_th){
    if(perr_reservoir>0){
      reservoir_state = SEALING;
      digitalWrite(PUMP1, LOW); digitalWrite(PUMP2, LOW);
      flag_hysteresis_reservoir = false;
      }
    else{
      reservoir_state = INFLATING;
      digitalWrite(PUMP1, HIGH);  digitalWrite(PUMP2, HIGH);
      flag_hysteresis_reservoir = true;
      }
  }
  else{
    if(flag_hysteresis_reservoir){
      reservoir_state = INFLATING;
      digitalWrite(PUMP1, HIGH);  digitalWrite(PUMP2, HIGH);
    }
    else{
      reservoir_state = SEALING;
      digitalWrite(PUMP1, LOW); digitalWrite(PUMP2, LOW);
    }
  }
}

void setReservoirState(){
  old_reservoir_state = reservoir_state;
}

void TargetHittingTriggered(){
  // trigger-based control
  PS_dir = abs(arm_kinematics.fPS - prev_fPS);
	PS_dir = (PS_alpha_dir * PS_dir) + (1.0 - PS_alpha_dir) * PS_prev_dir; // moving average
  if(!PS_switch){
    if(abs(PS_dir)>PS_thr_dir){ // change direction of FF based on threshold + hysteresis
      if(PS_counter<PS_counter_thr){PS_counter++;}
      else{
        if(PS_dir>0){PS_switch = true;}
        // else{PS_switch = false;} 20240317: non lo azzero più perché resta su, e si azzera solo una volta preso il target in matlab
      }
    }
    else{PS_counter = 0;}
  }
  PS_prev_dir = PS_dir;
  prev_fPS = arm_kinematics.fPS;
}

void EnduranceTest(){
  // act1 (shoulder), angle control (same code as automatic pressure control but for the angle)
  if(shoulder_angle_endurance == 0){pref1 = 0;}
  else{  
    if(shoulder_angle_endurance>90){shoulder_angle_endurance=90;}   // saturate pressure at maximum allowable angle (CAN also read from xlsx file, per ora non lo fa)
    angle_err=arm_kinematics.sEL-shoulder_angle_endurance; // sEL o sAZ? check ma intanto ho sostituito così non dà problemi il codice
    if(abs(angle_err) > angle_err_th){
      if(angle_err<0){pref1_endurance = pref1_endurance + 0.1; pref1 = pref1_endurance;} // inflate
      else{pref1_endurance = pref1_endurance-0.1; pref1 = pref1_endurance;} // adjust in case the angle increases too much
    }
    else{ // set actual pressure that matches the desired angle
      if(angle_err>=0){pref1_endurance = pmeas1; pref1 = pref1_endurance;}
    }
  }
  // act2 (elbow ext/flex) - setpoint already set in IO

}

void Actuate(){
  if(control_mode==6){ // if manually controlling through the buttons on the box - sistema, forse c'è un problema qua
    for(int k=0; k<2; k++){
      if(system_state[k] == INFLATING){Inflate(k);}
      else if(system_state[k] == VENTING){Vent(k);}
      else {Seal(k);}  // riprova con else if
      // Serial.print(system_state[k]);
    }
    // Serial.print(" | ");
  }
  else{   // controlling from the GUI
    for(int i=0; i<2; i++){
      if(system_state[i]!=old_system_state[i]){
        if(system_state[i] == INFLATING){Inflate(i);}
        else if(system_state[i] == VENTING){Vent(i);}
        else{Seal(i);}
      }
      else{
        if(PS_switch){  // raised during target-hitting task
          if(pmeas1>max_pressure_ps){system_state[0] = SEALING;} // saturate ps actuator with upper limit pressure
          if(pmeas2>max_pressure_ps){system_state[1] = SEALING;} // saturate ps actuator with upper limit pressure
        }
        else{
          if(i==0){if(pmeas1>max_pressure){system_state[i] == SEALING;}}
          else if(i==1){if(pmeas2>max_pressure){system_state[i] == SEALING;}}
        }
        }
      // update the state history
      old_system_state[i] = system_state[i];
      }
      
  }
}

void Inflate(int nb){
  if(nb==0){digitalWrite(VALVE1_IN, HIGH); digitalWrite(VALVE1_EX, LOW);}
  else {digitalWrite(VALVE2_IN, HIGH); digitalWrite(VALVE2_EX, LOW);}
  // digitalWrite(PUMP1, HIGH);
  // digitalWrite(PUMP2, HIGH);
  // Serial.print("inf");
  // Serial.print(nb);
}

void Vent(int nb){
  if(nb==0){digitalWrite(VALVE1_IN, LOW); digitalWrite(VALVE1_EX, HIGH);}
  else {digitalWrite(VALVE2_IN, LOW); digitalWrite(VALVE2_EX, HIGH);}
  // digitalWrite(PUMP1, LOW);
  // digitalWrite(PUMP2, LOW);
  // Serial.print("vent");
  // Serial.print(nb);
}

void Seal(int nb){
  if(nb==0){digitalWrite(VALVE1_IN, LOW); digitalWrite(VALVE1_EX, LOW);}
  else {digitalWrite(VALVE2_IN, LOW); digitalWrite(VALVE2_EX, LOW);}
  // digitalWrite(PUMP1, LOW);
  // digitalWrite(PUMP2, LOW);
  // Serial.print("seal");
  // Serial.print(nb);
}

// Vent pump line for a short time to avoid pump stucks at high pressure 
void DischargePumps(uint32_t Tstart){
  if((millis()-Tstart)<DISCHARGE_COUNTER_TH){digitalWrite(VALVE_DISCHARGE, HIGH);}
  else{digitalWrite(VALVE_DISCHARGE, LOW); discharging = false;}
}

void IdleControl(){
  if(pmeas1>IDLE_PMAX || pmeas2>IDLE_PMAX || flag_idle_start){
    flag_idle_start = true;
    counter_idle=counter_idle+1;
    if(counter_idle<COUNTER_IDLE_LIM){system_state[0] = VENTING; system_state[1] = VENTING;}
    else{system_state[0] = SEALING; system_state[1] = SEALING; flag_idle_start = false; counter_idle = 0;}
  }
}


void ControlBoxMode(){
    if (bt_inf) {system_state[(int)bt_swi] = INFLATING;}
    if (!bt_inf) {system_state[(int)bt_swi] = SEALING;}
    if (bt_ven) {system_state[(int)bt_swi] = VENTING;}
    if (!bt_ven) {system_state[(int)bt_swi] = SEALING;}
}