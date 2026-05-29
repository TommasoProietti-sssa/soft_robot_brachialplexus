#include <Wire.h>
#include <math.h>
#include <String.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
// #include "EMGFilters.h"
#include "Definitions.h"
#include "MathFunctions.h"  
#include "IO.h"
#include "Sensors.h"
#include "Controls.h"


// BASIC RULES.
// in .h include all the libraries needed
// in .cpp only include the associated .h file
// ifndef should be in .h files to avoid multiple inclusions 
// extern variables in .h files, to be used in .cpp files
// struct definitions in .h files plus extern struct in .h, to be used in .cpp files

// sample frequency
unsigned long previous_time;
unsigned long current_time;
unsigned long delta;
const unsigned long period = 1000/FREQ;
int serial_period_cnt = 1;
const int serial_period_thr = FREQ/SERIAL_COMMUNICATION_FREQUENCY;

// WiFi credentials to join transmitter's AP
const char ssid[] = "FeatherAP";
const char pass[] = "password123";




void setupWiFi(){
  // Set WiFi pins for the Feather M0 WiFi -- da qui alla fine del setup puoi farne una funzione
  WiFi.setPins(8, 7, 4, 2);

  // Connect to the AP (FeatherAP)
  int status = WL_IDLE_STATUS;
  Serial.print("Connecting to AP: ");
  Serial.println(ssid);
  while (status != WL_CONNECTED) {
    status = WiFi.begin(ssid, pass);
    Serial.print(".");
    delay(1000);
  }
  Serial.println();
  Serial.println("Connected to AP.");
  Serial.print("Receiver IP address: ");
  IPAddress ip = WiFi.localIP();
  Serial.print(ip[0]); Serial.print(".");
  Serial.print(ip[1]); Serial.print(".");
  Serial.print(ip[2]); Serial.print(".");
  Serial.println(ip[3]);

  // Attempt to connect to the TCP server at the transmitter's IP and port
  Serial.print("Connecting to TCP server at ");
  Serial.print(serverIP);
  Serial.print(":");
  Serial.println(serverPort);
  while (!tcpClient.connect(serverIP, serverPort)) {
    Serial.println("Connection failed, retrying...");
    delay(1000);
  }
  Serial.println("Connected to transmitter TCP server.");
}

void SetupPins(){
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  pinMode(PUMP1, OUTPUT);
  digitalWrite(PUMP1, LOW);
  pinMode(PUMP2, OUTPUT);
  digitalWrite(PUMP2, LOW);
  pinMode(VALVE1_IN, OUTPUT);
  digitalWrite(VALVE1_IN, LOW);
  pinMode(VALVE1_EX, OUTPUT);
  digitalWrite(VALVE1_EX, LOW);
  pinMode(VALVE2_IN, OUTPUT);
  digitalWrite(VALVE2_IN, LOW);
  pinMode(VALVE2_EX, OUTPUT);
  digitalWrite(VALVE2_EX, LOW);
  pinMode(VALVE_DISCHARGE, OUTPUT);
  digitalWrite(VALVE_DISCHARGE, LOW);
  // pinMode(BUT_INF, INPUT); •• staccati per il momento
  // pinMode(BUT_VEN, INPUT);
  // pinMode(SWITCH, INPUT);
  pinMode(TRIGGER_OTB,OUTPUT);
  digitalWrite(TRIGGER_OTB,LOW);
}

// ----------------- SETUP ------------------------- //

void setup(){
  // initialize serial comm with laptop for GUI
  Serial.setTimeout(5); // ms, remove delay in serial communication between feather and pyqt (default 1000ms)
  Serial.begin(460800);
  while(!Serial) delay(10);

  // Connect to transmitter's AP for IMU sensor data
  if (IMUS_CONNECTED){
    setupWiFi();
  }

  // Initialize struct that holds arm angles with empty values
  initialize_arm_kinematics();
  
  // Setup hw pins for pumps, valves, led, trigger
  SetupPins();

  previous_time = millis();  //initial start time
}




// -------------------- LOOP ----------------------- //

void loop(){
  current_time = millis();
  if (current_time - previous_time >= period) 
  {
    if (serial_period_cnt == serial_period_thr){
      // execute command line/GUI user inputs
      UserInput();

      // read imu data at a lower frequency (100 Hz)
      if (IMUS_CONNECTED){
        receiveImuData();
        compute_arm_kinematics();
      }
    }
    
    // trigger OTB
    if (trigger_otb){
      triggerOtb(); // Controlla con Serial.println(digitalRead(TRIGGER_OTB)); dopo averlo connesso con il 64+ altrimenti legge sempre 0
    }
    

    // reading pressure sensors
    GetPressure(); // pressure sensors, scommentala appena fatto prova con soli imu dallo slave e funziona
    

    // controls •• da ripristinare, verificare, pulire, aggiustare in senso logico anche rispetto alla gui ma per i test per dani ok
    if(control_mode==0){IdleControl();} // ok
    else if(control_mode==3){FatigueTest();} // ok
    // else if(control_mode==4){ThresholdControl();} // cancellata la funzione ma è rimasto angle_thcontrol che va levato poi e si leva questo control mode
    else if(control_mode==5){GravityCompensation();} // per ora con sEL ma in caso si potrà scegliere con quale sEL / sAZ
    else if(control_mode==6){ControlBoxMode();} // modalità coi pulsanti, mai andata falla funzionare
    else if(control_mode==7){CalibrateGC();} // ok non dipende dall'angolo ma solo dalla pressione massima impostata
    else if(control_mode==8){TargetHittingTriggered();} // ok
    else if(control_mode==9){EnduranceTest();}  // dovrebbe andare, ma vale per sEL / sAZ, vedi cosa vuoi fartene
    if(flag_control && control_mode!=1 && control_mode!=6 && control_mode!=8){AutomaticPressureControl();} // ok

    HandleReservoir(); // ok
    // actuate control if system state has changed (e.g. from venting to sealing)
    Actuate(); // ok, ma controlla la parte dei pulsanti sulla box

    // pumps discharging after each inflation for a short time
    if((old_system_state[0] == INFLATING && system_state[0] == SEALING)||(old_system_state[1] == INFLATING && system_state[1] == SEALING)||(old_reservoir_state == INFLATING && reservoir_state == SEALING))
    {discharging = true; counter_discharge = millis();}
    if(discharging){DischargePumps(counter_discharge);}
    
    // update reservoir state history
    setReservoirState();

    
    // // serial communication to GUI
    if (serial_period_cnt == serial_period_thr){
      // PrintIMUToSerial(); for debug
      Print2Serial_binary(); // new version binary 
      serial_period_cnt = 1;
    }

    // update timing variables - ho provato a metterli nel loop secondario di print seriale per vedere se rallentando è meglio
    delta = current_time - previous_time;
    previous_time = current_time;
    serial_period_cnt += 1;
  }
}