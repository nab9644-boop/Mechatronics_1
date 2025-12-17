#include <Wire.h>
#include <MPU6050_light.h>
#include "driver/mcpwm.h" // Motor hardware driver library

MPU6050 mpu(Wire);

float K_GAIN = 0.5; // 1.0 = Full power, 0.4 = 40% of the force


unsigned long loopTimer = 0;
const unsigned long STD_LOOP_TIME = 2000; // 2000 us = 2 ms = 500 Hz

float e0=0;
float e1=0;
float e2=0;
float u0=0;
float u0_m=0;
float u1=0;
float u2=0;
float angleoffset_pos=29.20; 
float angleoffset_neg=28.40; 
float angleerror=0; 
float targetPoint = 0.0;

//////////////////////////////////////////////////////
long prevoutput=0; 
//////////////////////////////////////////////////////

//////////////////////////////////////////Smart control for changing direction
bool currentDir = true;          
const int MAX_ACCEL = 100;
const int MIN_STABLE_FREQ = 50;
//////////////////////////////////////////////

static long lastAppliedFreq = -1;

//function prototypes
void resetvariables();
int iscubeready();
void setMotorMCPWM(long frequency); // New driver function

//motor variables
const int CLK_PIN = 26;    // Frequency pin
const int DIR_PIN = 27;    // Direction pin
const int BRAKE_PIN = 14;  // Brake pin

void setup() 
{
  Serial.begin(115200);

  // set LED
  pinMode(32, OUTPUT);
  
  // set motor pins
  // CLK_PIN does not require pinMode, it is handled by MCPWM
  pinMode(DIR_PIN, OUTPUT);
  pinMode(BRAKE_PIN, OUTPUT);
  digitalWrite(BRAKE_PIN, HIGH); // RELEASE BRAKE

  // --- MCPWM HARDWARE SETUP (Replaces tone/ledc) ---
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, CLK_PIN); 
  
  mcpwm_config_t pwm_config;
  pwm_config.frequency = 1000;    
  pwm_config.cmpr_a = 50.0;       // Fixed 50% duty cycle
  pwm_config.counter_mode = MCPWM_UP_COUNTER;
  pwm_config.duty_mode = MCPWM_DUTY_MODE_0;
  
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);
  mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0); // Start stopped
  // ----------------------------------------------------

  Wire.begin();
  Wire.setClock(1000000); // Fast I2C
  
  byte status = mpu.begin();
  ////////////////////////////////////////////////////
  mpu.setFilterGyroCoef(0.98); 
  ////////////////////////////////////////////////////
  if(status != 0)
  {
    Serial.println("Connection error");
    while(1);
  }
  delay(1000);
  mpu.calcOffsets();

  // check if cube is within +/- 5 degrees to start balancing
  iscubeready();
  ///////////////////////////////////////////////////////////

  loopTimer = micros();
}

void loop() 
{
    unsigned long now = micros();
    
    if (now - loopTimer < STD_LOOP_TIME) 
    {
      return;
    }
    loopTimer += STD_LOOP_TIME;
    
    if (now - loopTimer > STD_LOOP_TIME) 
    {
       loopTimer = now; // Forced reset
    }
    ///////////////////////////////////////////////////////////////////////////////////////
    mpu.update();
    float x = mpu.getAngleY();
    e0= (targetPoint - x) * 0.0174533; // *0.0174533 converts to radians
    
    // check if the cube is still upright
    if(fabs(e0)>0.30)
    {
      resetvariables();
      
      // Stop motor hardware
      mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0); 
      lastAppliedFreq = 0;
      
      iscubeready();
      loopTimer = micros();
    }
    else
    {
      u0 = 66.49812*e0 - 130.76531*e1 + 64.27504*e2 + 1.53846*u1 - 0.53846*u2;
      u0_m = u0 * K_GAIN; 
    }
    ///////////////////////////////
    
    // motor command

    // safe parameters for motor
    Serial.println(u0);
    float command=fabs(u0_m);
    if(command<0.01)
    {
      command=0;
    }
    if(command>2)
    {
      command=2;
    }

    // Note: Mapping from 100 to 3000 as in previous code
    long mappedFreq = map(command * 1000, 10, 2000, MIN_STABLE_FREQ, 3000);

    if (u0 < 0) mappedFreq = -mappedFreq;

    // check for maximum acceleration jump
    if(mappedFreq-prevoutput>MAX_ACCEL)
    {
      mappedFreq = prevoutput + MAX_ACCEL;
      prevoutput += MAX_ACCEL;
    }
    else if(mappedFreq-prevoutput<-MAX_ACCEL)
    {
      mappedFreq = prevoutput - MAX_ACCEL;
      prevoutput -= MAX_ACCEL;
    }
    else
    {
      prevoutput = mappedFreq;
    }
    //////////////////////////////////////
    
    bool requestedDir = (prevoutput > 0);
    long absFreq = abs(prevoutput);
    long freqToApply = 0;

    // Compute final target frequency
    if (absFreq < 10) freqToApply = 0;
    else if (absFreq < MIN_STABLE_FREQ) freqToApply = MIN_STABLE_FREQ;
    else freqToApply = absFreq;

    if (requestedDir != currentDir) {
        // Direction change: briefly turn off
        if (lastAppliedFreq != 0) {
            mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0); // Hardware STOP
            lastAppliedFreq = 0;
        }
        
        // KEEP ORIGINAL INVERTED LOGIC (LOW = Positive?)
        digitalWrite(DIR_PIN, requestedDir ? LOW : HIGH); 
        currentDir = requestedDir;
        
        // Apply new frequency
        if (freqToApply > 0) {
            setMotorMCPWM(freqToApply);
            //Serial.println(freqToApply);
            lastAppliedFreq = freqToApply;
        }
    }
    else {
        // Same direction: write PWM ONLY if value changes
        if (freqToApply != lastAppliedFreq) {
            if (freqToApply == 0) {
                mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0);
            } else {
                setMotorMCPWM(freqToApply);
                //Serial.println(freqToApply);
            }
            lastAppliedFreq = freqToApply;
        }
    }
    
    // shift variables
    e2 = e1;
    e1 = e0;
    u2 = u1; 
    u1 = u0;
    /////////////////

    ///////////////////////////////////////////////////////////////////////////////////////
    if (micros() - now > STD_LOOP_TIME) 
    {
      static long lastPrint = 0;
      if (millis() - lastPrint > 1000) { 
        lastPrint = millis();
        Serial.println("!!!!!!!");
      }
    }
}

// Helper to manage MCPWM complexity
void setMotorMCPWM(long frequency) {
    mcpwm_set_frequency(MCPWM_UNIT_0, MCPWM_TIMER_0, frequency);
    mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 50.0); // 50% duty
    mcpwm_start(MCPWM_UNIT_0, MCPWM_TIMER_0);
}

void resetvariables()
{
  e0=0.0;
  e1=0.0;
  e2=0.0;
  u0=0.0;
  u1=0.0;
  u2=0.0;
  prevoutput=0;
}

int iscubeready()
{
  digitalWrite(32, LOW);
  float dist=0;
  float x=0;
  do
  {
    int ready=0;
    do
    {
      mpu.update();
      x = mpu.getAngleY(); 
      float xrad = x * 0.0174533; 
      if (xrad > 0.35) 
      {
        // POSITIVE face
        targetPoint = angleoffset_pos + angleerror;
        ready=1;
      } 
      else if (xrad < -0.35) 
      {
        // NEGATIVE face
        targetPoint = -1.0 * (angleoffset_neg + angleerror);
        ready=1;
      }
    }
    while(ready==0);
    
    dist = fabs(targetPoint - x)* 0.0174533; 
  }
  while(dist>0.035);
  digitalWrite(32, HIGH);
  return 1;
}
