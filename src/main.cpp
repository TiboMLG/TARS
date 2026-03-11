/* 
  TARS - Telemetry & Aerial Runtime System
  Main control software for the TARS drone platform

  Assume this motor configuration:
     Front
  (1)   (2)
      |
      |
  (3)   (4)
     Rear
              
*/

#include <Wire.h>
#include <ICM_20948.h>
#include <MadgwickAHRS.h>
#include <IBusBM.h>
#include <ctime>
#include "pid.h"

// Loop frequency in Hz
int16_t LOOP_FREQUENCY = 100;

//====================
//  MOTOR PARAMETERS
//====================

const int FREQ_ESC = 250; // Hz
const int RES_ESC = 14; // Bits

const int PERIOD_ESC_US = 1000000 / FREQ_ESC;
const int MAX_DUTY = (1 << RES_ESC) - 1;

// Channels
const int MOTOR_1_CH = 0;
const int MOTOR_2_CH = 1;
const int MOTOR_3_CH = 2;
const int MOTOR_4_CH = 3;

// Pins
const int PIN_MOTOR_1 = 7;
const int PIN_MOTOR_2 = 6;
const int PIN_MOTOR_3 = 5;
const int PIN_MOTOR_4 = 4;


//====================
//  INSTANCES
//====================

// ICM20948 object with the ICM-20948 sensor on I2C bus
ICM_20948_I2C ICM;

// Madgwick filter object
Madgwick imuFilter; // Madgwick filter object
void storeIMUData();

// iBus object
IBusBM IBus;    // IBus object
const uint8_t ibus_rx = 2; // Serial RX pin

// Function prototypes
void receiver_to_angle(int rollRx, int pitchRx,
                       float &roll_setpoint, float &pitch_setpoint);

void receiver_to_rate(int rollRx, int pitchRx,
                      float &roll_setpoint, float &pitch_setpoint);

void receiver_to_rate(int yawRx, float &yaw_setpoint);

void motor_mixer(float input_throttle, float input_roll, float input_pitch, float input_yaw,
                  float &motor_1_cmd, float &motor_2_cmd, float &motor_3_cmd, float &motor_4_cmd);

void write_motor_us(uint8_t channel, uint16_t us);

// PID
Param roll_rate_to_pwm_param = {
  .kp = 0.6f,
  .ki = 3.5,
  .kd = 0.03f,
  .n = 100,
  .min_output = -400,
  .max_output = 400
};
PID roll_rate_to_pwm_pid(roll_rate_to_pwm_param);

Param pitch_rate_to_pwm_param = {
  .kp = 0.6f,
  .ki = 3.5f,
  .kd = 0.03f,
  .n = 100,
  .min_output = -400,
  .max_output = 400
};
PID pitch_rate_to_pwm_pid(pitch_rate_to_pwm_param);

Param yaw_rate_to_pwm_param = {
  .kp = 2.0f,
  .ki = 12.0f,
  .kd = 0.0f,
  .n = 100,
  .min_output = -400,
  .max_output = 400
};
PID yaw_rate_to_pwm_pid(yaw_rate_to_pwm_param);

//====================
//  GLOBAL VARIABLES
//====================

// Received commands from the IBus and store them
int pwm_roll_cmd = 1500;
int pwm_pitch_cmd = 1500;
int pwm_yaw_cmd = 1500;
int pwm_throttle_cmd = 1000;
int aux_1_cmd = 2000;
int aux_2_cmd = 2000;

int threshold_cut_off = 1050;

// Setpoints
float roll_setpoint, pitch_setpoint, yaw_setpoint;

// IMU values
float accX;
float accY;
float accZ;

float gyroX;
float gyroY;
float gyroZ;

float magX;
float magY;
float magZ;

// PWM motor inputs
float motor_1_cmd = 1000;
float motor_2_cmd = 1000;
float motor_3_cmd = 1000;
float motor_4_cmd = 1000;

float loop_time = 1.0/LOOP_FREQUENCY;

//====================
//  UTILS
//====================

// Debug mode (1 to enable)
#define DEBUG_MODE 1
#define DEBUG_DELAY 0
#define DEBUG_IMU 1
#define DEBUG_RX 1
#define DEBUG_SETPOINT 1
#define DEBUG_MOTOR_CMD 1

unsigned long last_debug_time = 0;
const int DEBUG_INTERVAL_MS = 500;

unsigned long t_0 = time(0);

//====================
//  SETUP & LOOP
//====================

void setup() {
  //==== Motors configuration (Native LEDC) ====
  // Timers configuration
  ledcSetup(MOTOR_1_CH, FREQ_ESC, RES_ESC);
  ledcSetup(MOTOR_2_CH, FREQ_ESC, RES_ESC);
  ledcSetup(MOTOR_3_CH, FREQ_ESC, RES_ESC);
  ledcSetup(MOTOR_4_CH, FREQ_ESC, RES_ESC);

  // Attach pins to channels
  ledcAttachPin(PIN_MOTOR_1, MOTOR_1_CH);
  ledcAttachPin(PIN_MOTOR_2, MOTOR_2_CH);
  ledcAttachPin(PIN_MOTOR_3, MOTOR_3_CH);
  ledcAttachPin(PIN_MOTOR_4, MOTOR_4_CH);

  // Calibrate ESC
  write_motor_us(MOTOR_1_CH, 2000);
  write_motor_us(MOTOR_2_CH, 2000);
  write_motor_us(MOTOR_3_CH, 2000);
  write_motor_us(MOTOR_4_CH, 2000);

  delay(1000);

  write_motor_us(MOTOR_1_CH, 1000);
  write_motor_us(MOTOR_2_CH, 1000);
  write_motor_us(MOTOR_3_CH, 1000);
  write_motor_us(MOTOR_4_CH, 1000);

  delay(5000); // Wait for the system to stabilize

  Serial.begin(115200);
  Serial1.begin(115200, SERIAL_8N1, ibus_rx);
  Wire.begin();
  Wire.setClock(400000);

  delay(1500);

  IBus.begin(Serial1, 1);
  delay(1000);  // Allow receiver to stabilize

  while(!Serial && !Serial1){};

  // ==== Initialize ICM-20948 ====
  // ICM.enableDebugging();  // Disabled to prevent serial overflow
  imuFilter.begin(LOOP_FREQUENCY);
  bool initialized = false;

  while(!initialized) {
    ICM.begin(Wire, 0);
    Serial.print("Initialization of ICM-20948 returned: ");
    Serial.println(ICM.statusString());

    if (ICM.status != ICM_20948_Stat_Ok) {
      Serial.println("Trying again...");
      delay(500);
    } else {
      Serial.println("ICM-20948 is initialized successfully!");
      initialized = true;
    }
  }

  //==== Configure ICM-20948 ====
  // Set full scale ranges for both acc and gyr
  ICM_20948_fss_t myFSS;

  myFSS.a = gpm8; // (ICM_20948_ACCEL_CONFIG_FS_SEL_e)

  myFSS.g = dps500; // (ICM_20948_GYRO_CONFIG_1_FS_SEL_e)

  ICM.setFullScale((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), myFSS);
  if (ICM.status != ICM_20948_Stat_Ok)
  {
    Serial.print(F("setFullScale returned: "));
    Serial.println(ICM.statusString());
  }

  // Set up Digital Low-Pass Filter configuration
  ICM_20948_dlpcfg_t myDLPcfg;
  myDLPcfg.a = acc_d50bw4_n68bw8; // (ICM_20948_ACCEL_CONFIG_DLPCFG_e)

  myDLPcfg.g = gyr_d51bw2_n73bw3; // (ICM_20948_GYRO_CONFIG_1_DLPCFG_e)

  ICM.setDLPFcfg((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), myDLPcfg);
  if (ICM.status != ICM_20948_Stat_Ok)
  {
    Serial.print(F("setDLPcfg returned: "));
    Serial.println(ICM.statusString());
  }

  // Choose whether or not to start the magnetometer
  ICM.startupMagnetometer();
  if (ICM.status != ICM_20948_Stat_Ok)
  {
    Serial.print(F("startupMagnetometer returned: "));
    Serial.println(ICM.statusString());
  }

  Serial.println();
  Serial.println(F("Configuration complete!"));
  
}

void loop() {
  unsigned long current_loop_start = millis();

  digitalWrite(LED_BUILTIN, HIGH);
  if(ICM.dataReady() && ICM.status == ICM_20948_Stat_Ok){
    ICM_20948_AGMT_t agmt = ICM.getAGMT();

    accX = ICM.accX();
    accY = ICM.accY();
    accZ = ICM.accZ();

    gyroX = ICM.gyrX();
    gyroY = ICM.gyrY();
    gyroZ = ICM.gyrZ();

    magX = ICM.magX();
    magY = ICM.magY();
    magZ = ICM.magZ();

    imuFilter.update(gyroX, gyroY, gyroZ, accX, accY, accZ, magX, magY, magZ);

  };

  pwm_roll_cmd = IBus.readChannel(0);
  pwm_pitch_cmd = IBus.readChannel(1);
  pwm_throttle_cmd = IBus.readChannel(2);
  pwm_yaw_cmd = IBus.readChannel(3);
  aux_1_cmd = IBus.readChannel(4);
  aux_2_cmd = IBus.readChannel(5);

  if (aux_1_cmd <= 1500 || pwm_throttle_cmd <= threshold_cut_off) {
    pwm_roll_cmd = IBus.readChannel(0);
    pwm_pitch_cmd = IBus.readChannel(1);
    pwm_throttle_cmd = IBus.readChannel(2);
    pwm_yaw_cmd = IBus.readChannel(3);

    motor_1_cmd = 1000;
    motor_2_cmd = 1000;
    motor_3_cmd = 1000;
    motor_4_cmd = 1000;
  }

  else {
    receiver_to_rate(pwm_roll_cmd, pwm_pitch_cmd,
                      roll_setpoint, pitch_setpoint);
    receiver_to_rate(pwm_yaw_cmd, yaw_setpoint);

    roll_rate_to_pwm_pid.computeDerivedGains(loop_time);
    pitch_rate_to_pwm_pid.computeDerivedGains(loop_time);
    yaw_rate_to_pwm_pid.computeDerivedGains(loop_time);

    float roll_motor_cmd = roll_rate_to_pwm_pid.tick(roll_setpoint, gyroX);
    float pitch_motor_cmd = pitch_rate_to_pwm_pid.tick(pitch_setpoint, gyroY);
    float yaw_motor_cmd = yaw_rate_to_pwm_pid.tick(yaw_setpoint, gyroZ);

    motor_mixer(pwm_throttle_cmd, roll_motor_cmd, pitch_motor_cmd, yaw_motor_cmd
                , motor_1_cmd, motor_2_cmd, motor_3_cmd, motor_4_cmd);
  }

  write_motor_us(MOTOR_1_CH, (int)motor_1_cmd);
  write_motor_us(MOTOR_2_CH, (int)motor_2_cmd);
  write_motor_us(MOTOR_3_CH, (int)motor_3_cmd);
  write_motor_us(MOTOR_4_CH, (int)motor_4_cmd);
  
  if (DEBUG_MODE == 1 && (millis() - last_debug_time > DEBUG_INTERVAL_MS)){
    last_debug_time = millis();

    Serial.println( (millis() - t_0) / 1000.0 );

    if (DEBUG_IMU == 1){
    // Debug IMU values
    Serial.println("IMU Data:");
    Serial.print(" | ");
    Serial.print("Roll: ");
    Serial.println(imuFilter.getRoll());
    Serial.print(" | ");
    Serial.print(" Pitch: ");
    Serial.println(imuFilter.getPitch());
    Serial.print(" | ");
    Serial.print(" Yaw: ");
    Serial.println(imuFilter.getYaw());

    Serial.print(" | ");
    Serial.print("X accel: ");
    Serial.println(ICM.accX());
    Serial.print(" | ");
    Serial.print(" Y accel: ");
    Serial.println(ICM.accY());
    Serial.print(" | ");
    Serial.print(" Z accel: ");
    Serial.println(ICM.accZ());

    Serial.print(" | ");
    Serial.print("X gyro: ");
    Serial.println(ICM.gyrX());
    Serial.print(" | ");
    Serial.print(" Y gyro: ");
    Serial.println(ICM.gyrY());
    Serial.print(" | ");
    Serial.print(" Z gyr: ");
    Serial.println(ICM.gyrZ());
    };

    if (DEBUG_RX == 1) {
      Serial.println("RX Data:"); 

      Serial.print("Roll input:");
      Serial.println(pwm_roll_cmd);

      Serial.print(" | ");

      Serial.print("Pitch input:");
      Serial.println(pwm_pitch_cmd);

      Serial.print(" | ");

      Serial.print("Throttle input:");
      Serial.println(pwm_throttle_cmd);

      Serial.print(" | ");

      Serial.print("Yaw input:");
      Serial.println(pwm_yaw_cmd);

      Serial.print(" | ");

      Serial.print("Aux 1 input:");
      Serial.println(aux_1_cmd);

      Serial.print(" | ");

      Serial.print("Aux 2 input:");
      Serial.println(aux_2_cmd);

      delay(0);
    };

    if (DEBUG_SETPOINT == 1) {
      Serial.println("Setpoint Data:"); 

      Serial.print(" | ");

      Serial.print("Roll setpoint:");
      Serial.println(roll_setpoint);

      Serial.print(" | ");

      Serial.print("Pitch setpoint:");
      Serial.println(pitch_setpoint);

      Serial.print(" | ");

      Serial.print("Yaw setpoint:");
      Serial.println(yaw_setpoint);

      delay(0);
    };
  
    if (DEBUG_MOTOR_CMD == 1){
      Serial.println("Motor Command Data:");
      Serial.print(" | ");
      Serial.print("Motor 1:");
      Serial.println(motor_1_cmd);
      Serial.print(" | ");
      Serial.print("Motor 2:");
      Serial.println(motor_2_cmd);
      Serial.print(" | ");
      Serial.print("Motor 3:");
      Serial.println(motor_3_cmd);
      Serial.print(" | ");
      Serial.print("Motor 4:");
      Serial.println(motor_4_cmd);
    }
  }

  // Loop timing control
  unsigned long elapsed = millis() - current_loop_start;
  long wait = (1000 / LOOP_FREQUENCY) - elapsed;
  if (wait > 0) delay(wait);
  
  loop_time = (millis() - current_loop_start) / 1000.0;
}

//====================
//  CUSTOM FUNCTIONS
//====================

void write_motor_us(uint8_t channel, uint16_t us) {
  // ESC security limits
  if (us < 1000) us = 1000;
  if (us > 2000) us = 2000;

  // Operation: (us / total_us_period) * max_res
  // Period (4ms) = 4000us. Resolution 14bits = 16383.
  // Example: 1000us -> 1000/4000 * 16383 = 4095
  // Example: 2000us -> 2000/4000 * 16383 = 8191
  
  uint32_t duty = (us * MAX_DUTY) / PERIOD_ESC_US;
  ledcWrite(channel, duty);
}

void receiver_to_angle(int rollRx, int pitchRx,
                       float &roll_setpoint, float &pitch_setpoint) {
  // Map receiver inputs to angle setpoints
  roll_setpoint = 0.06 * rollRx - 90.0f;   // Map to -30 to +30 degrees
  pitch_setpoint = 0.06 * pitchRx - 90.0f; // Map to -30 to +30 degrees
}

void receiver_to_rate(int rollRx, int pitchRx,
                      float &roll_setpoint, float &pitch_setpoint) {
  roll_setpoint = 0.06 * rollRx - 90.0f;  // Map to -30 to +30 degrees/s
  pitch_setpoint = 0.06 * pitchRx - 90.0f;  // Map to -30 to +30 degrees/s
}

void receiver_to_rate(int yawRx, float &yaw_setpoint) {
  // Map receiver inputs to yaw rate setpoint
  yaw_setpoint = 0.06 * yawRx - 90;     // Map to -30 to +30 degrees/s
}

void motor_mixer(float input_throttle, float input_roll, float input_pitch, float input_yaw,
                  float &motor_1_cmd, float &motor_2_cmd, float &motor_3_cmd, float &motor_4_cmd){
  motor_1_cmd = input_throttle + input_pitch - input_roll + input_yaw;
  motor_2_cmd = input_throttle - input_pitch - input_roll - input_yaw;
  motor_3_cmd = input_throttle + input_pitch + input_roll - input_yaw;
  motor_4_cmd = input_throttle - input_pitch + input_roll + input_yaw;
}