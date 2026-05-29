#ifndef IO_header
#define IO_header

#include "Definitions.h"
#include "Sensors.h"
#include "Controls.h"

// SW Safety 
extern float max_pressure; // overall maximum pressure allowed during operation

// user input vars
extern String user_input;
extern int tmp, tmp1, tmp2, tmp3, tmp4, tmpR; // user_input to int (tmp = full number, tmp1 = first digit, tmp2 = second digit, tmpR = rest of number)
extern unsigned long current_time, delta;

// counter for received GC calbration coefficients
// extern bool gc_calibrating; // set when GC calibration taking place, cleared when finished (to signal calibration end to GUI)
extern int cnt_GC_parameters;
extern float GC_coeffs[6]; // array to store coefficients of GC controller. considera di inizializzarlo con valori default
extern int gc_min_elev;   // minimum angle for GC assistance
// extern float gt_thr_dir; // threshold for changing direction - se funzionano le due soglie, cancella questa unica ••
extern float gt_thr_dir_ascending;  // threshold for changing direction - ascending phase
extern float gt_thr_dir_descending; // threshold for changing direction - descending phase
extern float max_press_calib; // maximum pressure allowed during calibration

// elbow control parameters
extern float elbow_thr_dir;  // threshold for detection of elbow flex-extension direction

// elbow rom off/on tests: it's used inside endurance mode (s.t. shoulder is controlled in angle and elbow in pressure)
extern bool perform_rom_repetition;


void Print2Serial_binary();
void UserInput();

#endif