#include <Wire.h>
#include <MPU6050_light.h>
#include "driver/mcpwm.h"

MPU6050 mpu(Wire);

// =============================================================
// --- TUNING PARAMETERS (PD) ---
// =============================================================
float Kp = 125.0;   
float Kd = 90;    

// --- PHYSICAL PARAMETERS ---
float angleoffset_pos = 29.20; 
float angleoffset_neg = 28.40; 
float angleerror = 0; 
float targetPoint = 0.0;

// Motor mapping
const int MIN_FREQ = 50;     // Slightly increased to guarantee startup torque (Kick)
const int MAX_FREQ = 3500;
const int MAX_ACCEL = 400;    // WARNING: 2000 was too high! Set to 100 for safety.

// Pins
const int CLK_PIN = 26;    
const int DIR_PIN = 27;    
const int BRAKE_PIN = 14;  

// Internal variables
unsigned long loopTimer = 0;
long prevFreq = 0;
bool currentDir = true;

// Function prototypes
void setMotorMCPWM(long frequency);
int iscubeready();
void resetvariables();

void setup() {
  Serial.begin(115200);
  
  pinMode(DIR_PIN, OUTPUT);
  pinMode(BRAKE_PIN, OUTPUT);
  digitalWrite(BRAKE_PIN, HIGH); // Brake released

  // MCPWM setup
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, CLK_PIN);
  mcpwm_config_t pwm_config;
  pwm_config.frequency = 1000;
  pwm_config.cmpr_a = 50.0;
  pwm_config.counter_mode = MCPWM_UP_COUNTER;
  pwm_config.duty_mode = MCPWM_DUTY_MODE_0;
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);
  mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0);

  Wire.begin();
  Wire.setClock(1000000);
  
  byte status = mpu.begin();
  mpu.setFilterGyroCoef(0.98); 
  if(status != 0) { Serial.println("Error"); while(1); }
  
  delay(1000);
  mpu.calcOffsets();
  
  // Safe waiting state
  iscubeready(); 
  
  loopTimer = micros();
}

void loop() {
  // 500 Hz loop
  if (micros() - loopTimer < 2000) return;
  loopTimer = micros();

  mpu.update();
  
  // 1. INPUT 
  float angle = mpu.getAngleY(); 
  float gyro  = mpu.getGyroY(); 
  
  float error = targetPoint - angle;

  // Safety cutoff 
  if (fabs(error) > 10.0) {
    resetvariables();
    mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0);
    prevFreq = 0;
    iscubeready(); 
    loopTimer = micros();
    return;
  }

  // 2. PD COMPUTATION 
  float pid_out = (Kp * error) + (Kd * -gyro); 

  // 3. "FRICTION COMPENSATION" MAPPING (Deadzone Jump)
  float command = fabs(pid_out);
  
  // Soft saturation
  if (command > 2000) command = 2000; 

  long targetFreq = 0;
  
  // Deadzone logic:
  // If the command is too small, stay at 0.
  // If it exceeds the threshold, jump IMMEDIATELY to MIN_FREQ (130 Hz).
  if (command > 5.0) { 
     targetFreq = map((long)command, 0, 2000, MIN_FREQ, MAX_FREQ);
  }

  // Target direction
  if (pid_out < 0) targetFreq = -targetFreq;

  // 4. PHYSICAL FILTER (Slew Rate)
  long diff = targetFreq - prevFreq;
  if (diff > MAX_ACCEL) prevFreq += MAX_ACCEL;
  else if (diff < -MAX_ACCEL) prevFreq -= MAX_ACCEL;
  else prevFreq = targetFreq;

  // 5. "STOP-SWAP-GO" DRIVER (Clean Direction Reversal)
  bool requestedDir = (prevFreq > 0);
  long absFreq = abs(prevFreq);

  // If direction change is required
  if (requestedDir != currentDir) {
      // 1. Immediate hardware stop (kills residual current)
      mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0);
      
      // 2. Change direction pin
      digitalWrite(DIR_PIN, requestedDir ? LOW : HIGH); 
      currentDir = requestedDir;
      
      // 3. Reset software inertia for this cycle (2 ms pause)
      // This forces a "micro-stop" that cleans the motion
      prevFreq = 0; 
  }
  else {
      // Same direction: power handling with minimum operating speed
      if (absFreq < MIN_FREQ) {
          // Below sustainable minimum: shut everything off
          mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0);
      } else {
          // Above minimum: drive motor
          setMotorMCPWM(absFreq);
      }
  }

  // Debug (every 100 ms)
  static long p = 0;
  if (millis() - p > 100) {
    p = millis();
    Serial.print("Err:"); Serial.print(error);
    Serial.print(" Out:"); Serial.println(prevFreq);
  }
}

void setMotorMCPWM(long frequency) {
    mcpwm_set_frequency(MCPWM_UNIT_0, MCPWM_TIMER_0, frequency);
    mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 50.0);
    mcpwm_start(MCPWM_UNIT_0, MCPWM_TIMER_0);
}

void resetvariables() {
  prevFreq = 0;
}

int iscubeready()
{
  mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0); 
  
  float dist=0;
  float x=0;
  
  do
  {
    int ready=0;
    do
    {
      mpu.update();
      x = mpu.getAngleY(); 
      if (x > 20.0) 
      {
        targetPoint = angleoffset_pos + angleerror;
        ready=1;
      } 
      else if (x < -20.0) 
      {
        targetPoint = -1.0 * (angleoffset_neg + angleerror);
        ready=1;
      }
    }
    while(ready==0);
    
    dist = fabs(targetPoint - x); 
  }
  while(dist > 2.0); 
  
  return 1;
}
