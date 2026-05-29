#ifndef Controls_header
#define Controls_header

#include "Definitions.h"
#include "Sensors.h"
#include "IO.h" // aggiunta il 20230109 per avere l'array di float GC_coeffs[6]

// general controls
extern int control_mode; // 0 = idle, 1 = manual, 2 = automatic, 3 = fatigue test, 4 = era threshold control - ora libero, 5 = gravity compensation, 6 = control box mode, 7 = GC calibration
extern bool flag_control;
// extern bool flag_hysteresis;
// high press discharge
extern uint32_t counter_discharge;
extern bool discharging;
// automatic control
extern float pref_automatic_control1; // store pref for the automatic control mode, act1
extern float pref_automatic_control2; // act2
extern float pref;
extern float pref1;
extern float pref2;
extern float pmeas;
extern float perr_th;
extern float perr1;
extern float perr2;
extern bool flag_hysteresis1;
extern bool flag_hysteresis2;
// reservoir
extern bool flag_hysteresis_reservoir;
extern float reservoir_pref;
extern int old_reservoir_state;
extern int reservoir_state;
extern uint32_t timer_reservoir;
extern float perr_reservoir;
// fatigue control
extern int ft_current_cycle;
extern int ft_needed_cycles; // if zero, then it's infinite cycles
extern int ft_duration; // [ms] duration of each subset of the cycle (hold, inflate, hold, deflate)
extern float ft_pref;
extern uint32_t ft_counter;
// threshold control - levale dall'io e poi cancellale anche qui
extern float angle_thcontrol;
extern float pref_thcontrol;
// idle control
extern int counter_idle;
extern bool flag_idle_start; // when true, start idle control for a few seconds despite the pressure
// system states
extern int old_system_state[2];
extern int system_state[2];
// gravity compensation
extern float gc_a; // pref = gc_a*elev^2 + gc_b*elev + gc_c
extern float gc_b;
extern float gc_c;
extern float gc_dir; // direction detector (upward vs downward) 
extern float gc_prev_dir;
extern float gc_alpha_dir; // filter coefficient for gc_dir 
extern int gc_counter; // hysterisis counter for changing direction
extern int gc_counter_thr;
extern bool gc_switch; // true = upward, false = downward
// gravity compensation calibration
extern float gc_calibration_max_angle;  // maximum angle to reach while calibrating (vieni qui a cambiarlo oppure settalo dall'interfaccia)
extern uint32_t gc_calibrate_t0;    // take time instant when GC calibration starts
extern uint32_t gc_calibration_timer;  // actual time elapsed while performing CG calibration
extern int gc_calibration_duration; // GC calibration cycle duration (fa che si possa impostare oppure torna qui a modificarla)
extern bool first_gc_calibration_cycle;
extern bool gc_calibrating;   // set when GC calibration taking place, cleared when finished (to signal calibration end to GUI)
extern bool ascending_phase;
extern float threshold_to_use;  // mechanism to choose among 2 different thresholds (especially needed for shoulder v2 to make descent harder than ascent)

// elbow flex-extension direction detection
extern float elbow_dir;
extern float elbow_prev_dir;
extern float elbow_alpha_dir;
extern int elbow_counter;
extern int elbow_counter_thr;
extern bool elbow_switch;
extern float prev_eFE;

// trigger-based ps target-hitting task
extern float PS_dir;
extern float PS_prev_dir;
extern float PS_alpha_dir;
extern float PS_thr_dir;
extern int PS_counter;
extern int PS_counter_thr;
extern bool PS_switch;
extern float max_pressure_ps;
extern bool single_targetHitting_task;
extern int opposite_actuator_idx;

// endurance test
extern float shoulder_angle_endurance;
extern float angle_err;
extern float angle_err_th;
extern float pref1_endurance;

// buttons on the control box
extern bool block_actuation; // to block actuation while pressing buttons to switch to/exit from control box mode
extern bool box_control_mode_on;
extern bool both_buttons_pressed_onset; // initialized as false, indicates whether both buttons on the box are being pressed together
extern bool buttons_released;
extern float buttons_time_delay; // to store time distance between button presses
extern unsigned long both_button_pressed_t0; // variable to store the timepoint when both buttons are pressed together
// automatic controls (synergistic) 
extern bool sinergy_out_mode;
extern bool sinergy_in_mode;
extern float max_pressure_elbow;



void AutomaticPressureControl();

void FatigueTest();
void CalibrateGC();
void GravityCompensation();
void HandleReservoir();
void setReservoirState();
void TargetHittingTriggered();
void EnduranceTest();
void Actuate();
void Inflate(int nb);
void Vent(int nb);
void Seal(int nb);
void IdleControl();
void DischargePumps(uint32_t Tstart);
void ControlBoxMode();

#endif