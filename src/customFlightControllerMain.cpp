#include <Arduino.h>
#include <Wire.h>
#include "SparkFun_BNO080_Arduino_Library.h"
#include "sbus.h"
#include <cstring>
#include <Watchdog_t4.h>

// MPU6050 Parameters

//Uncomment only one IMU
#define USE_MPU6050_I2C //Default
//#define USE_MPU9250_SPI

//Uncomment only one full scale gyro range (deg/sec)
#define GYRO_250DPS //Default
//#define GYRO_500DPS
//#define GYRO_1000DPS
//#define GYRO_2000DPS

//Uncomment only one full scale accelerometer range (G's)
#define ACCEL_2G //Default
//#define ACCEL_4G
//#define ACCEL_8G
//#define ACCEL_16G
#include "src/MPU6050/MPU6050.h"
MPU6050 mpu6050;

#define GYRO_FS_SEL_250    MPU6050_GYRO_FS_250
#define GYRO_FS_SEL_500    MPU6050_GYRO_FS_500
#define GYRO_FS_SEL_1000   MPU6050_GYRO_FS_1000
#define GYRO_FS_SEL_2000   MPU6050_GYRO_FS_2000
#define ACCEL_FS_SEL_2     MPU6050_ACCEL_FS_2
#define ACCEL_FS_SEL_4     MPU6050_ACCEL_FS_4
#define ACCEL_FS_SEL_8     MPU6050_ACCEL_FS_8
#define ACCEL_FS_SEL_16    MPU6050_ACCEL_FS_16

#define GYRO_SCALE GYRO_FS_SEL_250
#define GYRO_SCALE_FACTOR 131.0

#define ACCEL_SCALE ACCEL_FS_SEL_2
#define ACCEL_SCALE_FACTOR 16384.0

// 1. Create your ultra-fast custom crash handler
FASTRUN void my_instant_reset_isr(void) {
    __disable_irq(); // Instantly kill all interrupts to prevent further chaos
    
    // Force an immediate hardware-level system reset via the ARM core register
    (*(volatile uint32_t *)0xE000ED0C) = 0x05FA0004; 
    
    while (1); // Hold execution until the chip physically reboots
}

WDT_T4<WDT1> watchdog;
bfs::SbusRx sbus_rx(&Serial2);
bfs::SbusData data;
BNO080 BNO080IMU;
HardwareSerial& BTserial = Serial5;

// General Variables

int motor_max = 1850;
int motor_min = 1070;
float dt = 0.003f, imu_dt = 0.003f;
unsigned long prev_time = 0, prev_imu_time = 0;
unsigned long current_time = 0,current_imu_time = 0;
unsigned long last_received_signal = 0;
bool armed = false;
bool override_arm = false;
int rx_channels[16] = {1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500,
                      1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
int throttle = 0;
float roll_angle_sp = 0, pitch_angle_sp = 0, yaw_rate_sp = 0;
float pid_out_roll_angle = 0, pid_out_pitch_angle = 0, pid_out_roll_rate = 0, pid_out_pitch_rate = 0, pid_out_yaw_rate = 0;
int M1_output = 0, M2_output = 0, M3_output = 0, M4_output = 0;


// IMU Measurements

float roll_angle = 0, pitch_angle = 0, roll_rate = 0, pitch_rate = 0, yaw_rate = 0;

// PID Constants

// Angle Control

float i_limit = 25.0;
float Kp_roll_angle = 0.17;   // was 0.2
float Ki_roll_angle = 0.17;    //was 0.3
float Kd_roll_angle = -0.07; //was 0.05

float Kp_pitch_angle = 0.17;   //was 0.2
float Ki_pitch_angle = 0.17;   //was 0.3
float Kd_pitch_angle = -0.07;  //was 0.05

// Rate Control

float Kp_yaw_rate = 0.3;           //was 0.3 After tuning: 0.35
float Ki_yaw_rate = 0.05;          //was 0.05 After tuning: 0.25
float Kd_yaw_rate = 0.00013;       //was 0.00015 After tuning: 0.00013

// Errors: current, previous and total

float err_roll_angle = 0, total_err_roll_angle = 0;
float err_pitch_angle = 0, total_err_pitch_angle = 0;
float err_yaw_rate = 0, prev_err_yaw_rate = 0, total_err_yaw_rate = 0;
float err_pitch_rate = 0, prev_err_pitch_rate = 0, total_err_pitch_rate = 0;
float err_roll_rate = 0, prev_err_roll_rate = 0, total_err_roll_rate = 0;

// Max Rates/Angles

float max_roll_angle = 30, max_pitch_angle = 30, max_yaw_rate = 120;


// Variable lookup table for remote parameter tuning
// Allows setting PID gains and limits via Bluetooth without recompiling

struct VarEntry {
    const char* name;
    void* ptr;
    bool is_float;  // true for float, false for int
};

const VarEntry varTable[] = {
    {"i_limit", &i_limit, true},
    {"Kp_roll_angle", &Kp_roll_angle, true},
    {"Ki_roll_angle", &Ki_roll_angle, true},
    {"Kd_roll_angle", &Kd_roll_angle, true},
    {"Kp_pitch_angle", &Kp_pitch_angle, true},
    {"Ki_pitch_angle", &Ki_pitch_angle, true},
    {"Kd_pitch_angle", &Kd_pitch_angle, true},
    {"Kp_yaw_rate", &Kp_yaw_rate, true},
    {"Ki_yaw_rate", &Ki_yaw_rate, true},
    {"Kd_yaw_rate", &Kd_yaw_rate, true},
    {"max_roll", &max_roll_angle, true},
    {"max_pitch", &max_pitch_angle, true},
    {"max_yaw", &max_yaw_rate, true},
    {"motor_max", &motor_max, false},
    {"motor_min", &motor_min, false},
    {nullptr, nullptr, false}  // Sentinel
};



// Functions

/*
void enableMotor(int pin, int us) {
  int duty = map(1000, 0, 20000, 0, 65535);
  if (armed || us == 1000 || override_arm) {
    duty = map(constrain(us, 1000, motor_max), 0, 20000, 0, 65535);
  }
  analogWrite(pin, duty);
}
*/


void enableMotor(int pin, int us) {
  // 1. If disarmed and no override, strictly force the signal to 1000us idle
  int throttle_us = (armed || override_arm) ? us : 1000;
  
  // 2. Bound the signal to safe limits (1000us to your motor_max)
  throttle_us = constrain(throttle_us, 1000, motor_max);
  
  // 3. 50Hz Math: Total period is 20,000 microseconds.
  // Map the pulse width directly into the Teensy's 16-bit hardware PWM range.
  int duty = map(throttle_us, 0, 20000, 0, 65535);
  
  analogWrite(pin, duty);
}


void arm() {
  if (rx_channels[4] < 1500 && rx_channels[4] > 995 && rx_channels[2] < 1050 && rx_channels[2] > 995) {
    armed = true;
  }
}

bool updateRXData() {
  if (sbus_rx.Read()) {
    data = sbus_rx.data();
    for (int8_t i = 0; i < data.NUM_CH; i++) {
      rx_channels[i] = (data.ch[i] - 365) * 1000 / 1284 + 1000;
    }
    last_received_signal = current_time;
    if (rx_channels[4] >= 1500) {
      armed = false;
    }
    return true;
  }
  else if(current_time - last_received_signal > 200000)
  {
    rx_channels[4] = 2000;
    armed = false;
  }
  return false;
}

bool updateIMUData() {
  if (BNO080IMU.dataAvailable()) {
    roll_angle = BNO080IMU.getPitch() * 57.29577;
    pitch_angle = BNO080IMU.getRoll() * 57.29577;
    roll_rate = BNO080IMU.getGyroY() * 57.29577;
    pitch_rate = BNO080IMU.getGyroX() * 57.29577;
    yaw_rate = BNO080IMU.getGyroZ() * 57.29577;
    return true;
  }
  return false;
}

void loopRate(int freq) {
  unsigned long period_us = 1000000UL / (unsigned long)freq;
  unsigned long start = micros();
  while ((micros() - start) < period_us) {
    // busy wait to maintain loop rate
  }
}

int x2212ToX2216Signal(int m2_signal)
{
  int desired_rpm = int(-2100+2.74*m2_signal-6.26*pow(10,-4)*pow(m2_signal,2));
  return constrain(int(1028+0.334*desired_rpm+5.17*pow(10,-4)*pow(desired_rpm,2)), motor_min, motor_max);
}

void motorMixing() {
  float throttle_ratio = float(rx_channels[2] - 1000)/1000; // between 0 and 1
  M1_output = int(constrain(motor_min + (motor_max-motor_min)*(throttle_ratio - pid_out_pitch_angle - pid_out_roll_angle - pid_out_yaw_rate), motor_min, motor_max));
  M2_output = int(constrain(motor_min + (motor_max-motor_min)*(throttle_ratio + pid_out_pitch_angle - pid_out_roll_angle + pid_out_yaw_rate), motor_min, motor_max));
  M3_output = int(constrain(motor_min + (motor_max-motor_min)*(throttle_ratio - pid_out_pitch_angle + pid_out_roll_angle + pid_out_yaw_rate), motor_min, motor_max));
  M4_output = int(constrain(motor_min + (motor_max-motor_min)*(throttle_ratio + pid_out_pitch_angle + pid_out_roll_angle - pid_out_yaw_rate), motor_min, motor_max));

  enableMotor(1, M1_output);
  enableMotor(2, M2_output);
  enableMotor(3, M3_output);
  enableMotor(4, M4_output);

}



void computeAnglePID() {

  //Roll
  total_err_roll_angle = total_err_roll_angle + err_roll_angle*imu_dt;
  if (throttle <= motor_min) { 
    total_err_roll_angle = 0;
  }
  total_err_roll_angle = constrain(total_err_roll_angle, -i_limit, i_limit);
  pid_out_roll_angle = 0.01*(Kp_roll_angle*err_roll_angle + Ki_roll_angle*total_err_roll_angle - Kd_roll_angle*roll_rate);

  //Pitch
  total_err_pitch_angle = total_err_pitch_angle + err_pitch_angle*imu_dt;
  if (throttle <= motor_min) {
    total_err_pitch_angle = 0;
  }
  total_err_pitch_angle = constrain(total_err_pitch_angle, -i_limit, i_limit); 
  pid_out_pitch_angle = .01*(Kp_pitch_angle*err_pitch_angle + Ki_pitch_angle*total_err_pitch_angle - Kd_pitch_angle*pitch_rate);

  //Yaw
  total_err_yaw_rate = total_err_yaw_rate + err_yaw_rate*imu_dt;
  if (throttle <= motor_min) {
    total_err_yaw_rate = 0;
  }
  total_err_yaw_rate = constrain(total_err_yaw_rate, -i_limit, i_limit);
  pid_out_yaw_rate = .01*(Kp_yaw_rate*err_yaw_rate + Ki_yaw_rate*total_err_yaw_rate + Kd_yaw_rate*(err_yaw_rate - prev_err_yaw_rate)/imu_dt); //Scaled by .01 to bring within -1 to 1 range

  prev_err_yaw_rate = err_yaw_rate;

  pid_out_roll_angle = constrain(pid_out_roll_angle, -0.2, 0.2);
  pid_out_pitch_angle = constrain(pid_out_pitch_angle, -0.2, 0.2);
  pid_out_yaw_rate = constrain(pid_out_yaw_rate, -0.2, 0.2);
/*
  Serial.print("Upper_Limit:");
  Serial.print(0.2);
  Serial.print(",");
  Serial.print("Lower_Limit:");
  Serial.print(-0.2);
  Serial.print(",");
  Serial.print("P_pitch:");
  Serial.print(Kp_pitch_angle*err_pitch*0.01);
  Serial.print(",");
  Serial.print("I_Pitch:");
  Serial.print(Ki_pitch_angle*total_err_pitch*0.01);
  Serial.print(",");
  Serial.print("D_Pitch:");
  Serial.println(Kd_pitch_angle*pitch_rate*0.01);
  */
}


void setVariable(const char* name, float value) {
    for (int i = 0; varTable[i].name != nullptr; i++) {
        if (strcmp(varTable[i].name, name) == 0) {
            if (varTable[i].is_float) {
                *(float*)varTable[i].ptr = value;
                BTserial.print(name);
                BTserial.print(" was set to: ");
                BTserial.println(value);
            } else {
                *(int*)varTable[i].ptr = (int)value;
                BTserial.print(name);
                BTserial.print(" was set to: ");
                BTserial.println((int)value);
            }
            return;
        }
    }
    BTserial.print("Unknown variable: ");
    BTserial.println(name);
}

void printVariable(const char* name) {
    for (int i = 0; varTable[i].name != nullptr; i++) {
        if (strcmp(varTable[i].name, name) == 0) {
            BTserial.print(name);
            BTserial.print(" = ");
            if (varTable[i].is_float) {
                BTserial.println(*(float*)varTable[i].ptr);
            } else {
                BTserial.println(*(int*)varTable[i].ptr);
            }
            return;
        }
    }
    BTserial.print("Unknown variable: ");
    BTserial.println(name);
}



void btComm() {
  // Static variables keep their data between function calls
  static char buffer[64]; // Array to hold incoming characters
  static byte index = 0;  // Keeps track of our position in the array

  // Read all currently available characters, but DO NOT wait if none are there
  while (BTserial.available() > 0) {
    char incomingChar = BTserial.read();

    // 1. Check if the message is finished (Newline character received)
    if (incomingChar == '\n') {
      buffer[index] = '\0'; // Add null-terminator so C knows the string is done
      
      // 2. Parse the completed message
      char* equalsSign = strchr(buffer, '='); // Find the position of '='

      if (equalsSign == nullptr) {
        // No '=' found, meaning we are just printing a variable
        // Trim whitespace from buffer
        int len = strlen(buffer);
        while (len > 0 && isspace(buffer[len - 1])) {
          buffer[--len] = '\0';
        }
        printVariable(buffer);
      } 
      else {
        // '=' found, meaning we are setting a variable
        *equalsSign = '\0'; // Replace '=' with '\0' to split the buffer into two strings
        
        char* name = buffer;        // The first part is the name
        char* valueStr = equalsSign + 1; // The second part is the value
        float value = atof(valueStr);    // Convert C-string to float
        
        setVariable(name, value);
      }

      // 3. Reset the index so the next message starts at the beginning of the buffer
      index = 0;
    } 
    // 4. If it's a normal character, add it to the buffer
    else if (incomingChar != '\r') { // Ignore carriage returns
      if (index < 62) { // Prevent buffer overflow
        buffer[index] = incomingChar;
        index++;
      }
    }
  }
}


void setup() {

  // 2. ABSOLUTE FIRST THING: Clamp motor pins to LOW so they never float
  analogWriteFrequency(1, 50);
  analogWriteFrequency(2, 50);
  analogWriteFrequency(3, 50);
  analogWriteFrequency(4, 50);
  analogWriteResolution(16);
  enableMotor(1, 1000);
  enableMotor(2, 1000);
  enableMotor(3, 1000);
  enableMotor(4, 1000);

// 3. Directly overwrite the vector table (No "extern" declaration needed!)
  // We add a quick cast (void (*)()) to ensure compatibility with all Teensy core versions
  _VectorsRam[3] = (void (*)())my_instant_reset_isr; // Hard Fault
  _VectorsRam[4] = (void (*)())my_instant_reset_isr; // Memory Management Fault
  _VectorsRam[5] = (void (*)())my_instant_reset_isr; // Bus Fault
  _VectorsRam[6] = (void (*)())my_instant_reset_isr; // Usage Fault

  pinMode(13, OUTPUT);
  digitalWrite(13, HIGH);
  delay(500);
  digitalWrite(13, LOW);

  // Set PWM frequency for motors to 400Hz and resolution to 16 bits

  Serial.begin(115200);
  BTserial.begin(9600);
  Serial.setTimeout(100);
  sbus_rx.Begin();

  // Initialize I2C communication and IMU

  Wire.begin();
  BNO080IMU.begin();
  Wire.setClock(400000);
  BNO080IMU.enableAccelerometer(2);
  BNO080IMU.enableRotationVector(2);
  BNO080IMU.enableGyro(2);


  // Configure the Watchdog Timer for 100 milliseconds
  WDT_timings_t config;
  config.timeout = 100; // 100ms timeout
  watchdog.begin(config);

  delay(3000);

  prev_time = micros();
  prev_imu_time = prev_time;
  last_received_signal = prev_time;
}


void loop() {
  watchdog.feed();
  current_time = micros();
  dt = (current_time - prev_time) / 1000000.0f;
  prev_time = current_time;
  
  updateRXData();

  // Only update control outputs if we have new IMU data to prevent running the PID loop with stale measurements

  if(updateIMUData())
  {
    current_imu_time = micros();
    imu_dt = (current_imu_time - prev_imu_time) / 1000000.0f;
    prev_imu_time = current_imu_time;
    arm();

    roll_angle_sp = float(rx_channels[0] - 1500) * max_roll_angle / 500;
    pitch_angle_sp = float(rx_channels[1] - 1500) * max_pitch_angle / 500;
    yaw_rate_sp = float(rx_channels[3] - 1500) * max_yaw_rate / 500;

    err_yaw_rate = yaw_rate - yaw_rate_sp;
    err_roll_angle = roll_angle - roll_angle_sp;
    err_pitch_angle = pitch_angle - pitch_angle_sp;

    throttle = motor_min + int(rx_channels[2] - 1000) * ((float(motor_max - motor_min) / 1000));

    computeAnglePID();
    
  }

  motorMixing();
  btComm();
  loopRate(2000);
  /*
  // Direct throttle control
  //override_arm =  true;
  enableMotor(1, rx_channels[2]);
  enableMotor(2, rx_channels[2]);
  enableMotor(3, rx_channels[2]);
  enableMotor(4, rx_channels[2]);
  Serial.println(rx_channels[2]);
  */  
}