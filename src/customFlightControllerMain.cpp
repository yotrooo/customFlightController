#include <Arduino.h>
#include <Wire.h>
#include "SparkFun_BNO080_Arduino_Library.h"
#include "sbus.h"
#include <cstring>
#include <Watchdog_t4.h>
#include <complex>
#include "sliding_dft.hpp" // Use quotes "" because it is a local file, not <>

// MPU6050 Parameters

// Uncomment only one IMU
#define USE_MPU6050_I2C // Default
// #define USE_MPU9250_SPI

// MPU6050 bus/address selection
#define MPU6050_I2C_BUS Wire1
#define MPU6050_I2C_CLOCK 400000
#define MPU6050_I2C_ADDRESS MPU6050_ADDRESS_AD0_LOW
// If your MPU6050 AD0 pin is pulled high, uncomment the line below instead:
// #define MPU6050_I2C_ADDRESS MPU6050_ADDRESS_AD0_HIGH

// Uncomment only one full scale gyro range (deg/sec)
#define GYRO_250DPS // Default
// #define GYRO_500DPS
// #define GYRO_1000DPS
// #define GYRO_2000DPS

// Uncomment only one full scale accelerometer range (G's)
#define ACCEL_2G // Default
// #define ACCEL_4G
// #define ACCEL_8G
// #define ACCEL_16G
#include "MPU6050/MPU6050.h"
MPU6050 mpu6050(MPU6050_I2C_ADDRESS);

#define GYRO_FS_SEL_250 MPU6050_GYRO_FS_250
#define GYRO_FS_SEL_500 MPU6050_GYRO_FS_500
#define GYRO_FS_SEL_1000 MPU6050_GYRO_FS_1000
#define GYRO_FS_SEL_2000 MPU6050_GYRO_FS_2000
#define ACCEL_FS_SEL_2 MPU6050_ACCEL_FS_2
#define ACCEL_FS_SEL_4 MPU6050_ACCEL_FS_4
#define ACCEL_FS_SEL_8 MPU6050_ACCEL_FS_8
#define ACCEL_FS_SEL_16 MPU6050_ACCEL_FS_16

#define GYRO_SCALE GYRO_FS_SEL_250
#define GYRO_SCALE_FACTOR 131.0

#define ACCEL_SCALE ACCEL_FS_SEL_2
#define ACCEL_SCALE_FACTOR 16384.0

static SlidingDFT<float, 512> dft;
bool enough_samples = false;
float max_magnitude = 0.0f;
int peak_bin = 0;
static int display_counter = 0;

// Filter parameters - Defaults tuned for 2kHz loop rate; Do not touch unless you know what you are doing:
float B_madgwick = 0.04; // Madgwick filter parameter
float B_accel = 0.32;    // Accelerometer LP filter paramter, (MPU6050 default: 0.14. MPU9250 default: 0.2)
float B_gyro = 0.32;     // Gyro LP filter paramter, (MPU6050 default: 0.1. MPU9250 default: 0.17)

// IMU calibration parameters - calibrate IMU using calculate_IMU_error() in the void setup() to get these values, then comment out calculate_IMU_error()
float AccErrorX = 0.0;
float AccErrorY = 0.0;
float AccErrorZ = 0.0;
float GyroErrorX = -1.58;
float GyroErrorY = -5.24;
float GyroErrorZ = -0.89;

// IMU:
float AccX, AccY, AccZ;
float AccX_prev, AccY_prev, AccZ_prev;
float GyroX, GyroY, GyroZ;
float GyroX_prev, GyroY_prev, GyroZ_prev;

float q0 = 1.0f; // Initialize quaternion for madgwick filter
float q1 = 0.0f;
float q2 = 0.0f;
float q3 = 0.0f;

// SD Logging parameters

#include <SD.h>
#include <TimeLib.h>

const int chipSelect = 10;
#define SAMPRATE 2000

typedef struct tSample
{
  uint32_t useconds;
  uint32_t micro_spare;
  unsigned long current_time;
  float AccX, AccY, AccZ;
  float GyroX, GyroY, GyroZ;
  int M1_output, M2_output, M3_output, M4_output;
  int throttle;
  float roll_angle, pitch_angle;
} sampletype;

#define SAMPLESPERBUFFER 1024
tSample buffer1[SAMPLESPERBUFFER];
tSample buffer2[SAMPLESPERBUFFER];

tSample *adcptr = NULL;
tSample *sdptr = NULL;

static uint32_t samplecount = 0;
volatile uint32_t bufferindex = 0;
volatile uint32_t overflows = 0;

IntervalTimer CollectionTimer;
File adcFile;

// 1. Create your ultra-fast custom crash handler
FASTRUN void my_instant_reset_isr(void)
{
  __disable_irq(); // Instantly kill all interrupts to prevent further chaos

  // Force an immediate hardware-level system reset via the ARM core register
  (*(volatile uint32_t *)0xE000ED0C) = 0x05FA0004;

  while (1)
    ; // Hold execution until the chip physically reboots
}

WDT_T4<WDT1> watchdog;
bfs::SbusRx sbus_rx(&Serial2);
bfs::SbusData data;
BNO080 BNO080IMU;
HardwareSerial &BTserial = Serial5;

// General Variables

int motor_max = 1850;
int motor_min = 1070;
float dt = 0.003f;
unsigned long prev_time = 0;
unsigned long current_time = 0;
unsigned long abs_time = 0;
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

float roll_angle = 0, pitch_angle = 0, yaw_angle = 0, roll_rate = 0, pitch_rate = 0, yaw_rate = 0;

// PID Constants

// Angle Control

float i_limit = 25.0;
float Kp_roll_angle = 0.17;  // was 0.2
float Ki_roll_angle = 0.17;  // was 0.3
float Kd_roll_angle = -0.07; // was 0.05

float Kp_pitch_angle = 0.17;  // was 0.2
float Ki_pitch_angle = 0.17;  // was 0.3
float Kd_pitch_angle = -0.07; // was 0.05

// Rate Control

float Kp_yaw_rate = 0.3;     // was 0.3 After tuning: 0.35
float Ki_yaw_rate = 0.05;    // was 0.05 After tuning: 0.25
float Kd_yaw_rate = 0.00013; // was 0.00015 After tuning: 0.00013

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

struct VarEntry
{
  const char *name;
  void *ptr;
  bool is_float; // true for float, false for int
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
    {nullptr, nullptr, false} // Sentinel
};

// Functions

// SD Logging Functions

void ADC_ISR(void)
{
  tSample *sptr;
  static uint32_t lastmicros;
  if (adcptr == NULL)
    return;

  if (bufferindex >= SAMPLESPERBUFFER)
  {
    if (sdptr != NULL)
      overflows++;
    sdptr = adcptr;
    bufferindex = 0;
    adcptr = (adcptr == buffer1) ? buffer2 : buffer1;
  }

  sptr = (tSample *)&adcptr[bufferindex];

  sptr->useconds = now();
  sptr->micro_spare = uint32_t(micros() - lastmicros);
  lastmicros = micros();

  sptr->AccX = AccX;
  sptr->AccY = AccY;
  sptr->AccZ = AccZ;
  sptr->GyroX = GyroX;
  sptr->GyroY = GyroY;
  sptr->GyroZ = GyroZ;
  sptr->M1_output = M1_output;
  sptr->M2_output = M2_output;
  sptr->M3_output = M3_output;
  sptr->M4_output = M4_output;
  sptr->throttle = throttle;
  sptr->roll_angle = roll_angle;
  sptr->pitch_angle = pitch_angle;
  sptr->current_time = current_time;

  samplecount++;
  bufferindex++;
}

time_t getTeensy3Time()
{
  return Teensy3Clock.get();
}

void dateTime(uint16_t *date, uint16_t *time)
{
  *date = FAT_DATE(year(), month(), day());
  *time = FAT_TIME(hour(), minute(), second());
}

bool StartSDCard()
{
  if (!SD.begin(chipSelect))
    return false;
  SdFile::dateTimeCallback(dateTime);
  return true;
}

// SMART FILE NAMING: Prevents overwriting if clock is reset
char *NewFileName(void)
{
  static char fname[36];
  for (int i = 0; i < 1000; i++)
  {
    sprintf(fname, "LOG_%03d.dat", i);
    if (!SD.exists(fname))
    {
      break; // Found an unused name!
    }
  }
  return &fname[0];
}

void CheckFileState(void)
{
  if (sdptr != NULL)
  {
    if (adcFile)
    {
      // Safely cast the struct pointer to a byte array for writing
      adcFile.write((const uint8_t *)sdptr, SAMPLESPERBUFFER * sizeof(tSample));
      adcFile.flush();
    }
    sdptr = NULL;
  }
}

/*
void enableMotor(int pin, int us) {
  int duty = map(1000, 0, 20000, 0, 65535);
  if (armed || us == 1000 || override_arm) {
    duty = map(constrain(us, 1000, motor_max), 0, 20000, 0, 65535);
  }
  analogWrite(pin, duty);
}
*/

void enableMotor(int pin, int us)
{
  // 1. If disarmed and no override, strictly force the signal to 1000us idle
  int throttle_us = (armed || override_arm) ? us : 1000;

  // 2. Bound the signal to safe limits (1000us to your motor_max)
  throttle_us = constrain(throttle_us, 1000, motor_max);

  // 3. 50Hz Math: Total period is 20,000 microseconds.
  // Map the pulse width directly into the Teensy's 16-bit hardware PWM range.
  int duty = map(throttle_us, 0, 20000, 0, 65535);

  analogWrite(pin, duty);
}

void arm()
{
  if (rx_channels[4] < 1500 && rx_channels[4] > 995 && rx_channels[2] < 1050 && rx_channels[2] > 995)
  {
    armed = true;
  }
}

bool updateRXData()
{
  if (sbus_rx.Read())
  {
    data = sbus_rx.data();
    for (int8_t i = 0; i < data.NUM_CH; i++)
    {
      rx_channels[i] = (data.ch[i] - 365) * 1000 / 1284 + 1000;
    }
    last_received_signal = current_time;
    if (rx_channels[4] >= 1500)
    {
      armed = false;
    }
    return true;
  }
  else if (current_time - last_received_signal > 200000)
  {
    rx_channels[4] = 2000;
    armed = false;
  }
  return false;
}

bool updateBNO080Data()
{
  if (BNO080IMU.dataAvailable())
  {
    /*
    roll_angle = BNO080IMU.getPitch() * 57.29577;
    pitch_angle = BNO080IMU.getRoll() * 57.29577;
    roll_rate = BNO080IMU.getGyroY() * 57.29577;
    pitch_rate = BNO080IMU.getGyroX() * 57.29577;
    yaw_rate = BNO080IMU.getGyroZ() * 57.29577;
    */

    Serial.print(">roll angle BNO080:");
    Serial.println(BNO080IMU.getPitch() * 57.29577);
    Serial.print(">roll angle:");
    Serial.println(roll_angle);
    Serial.print(">pitch angle BNO080:");
    Serial.println(BNO080IMU.getRoll() * 57.29577);
    Serial.print(">pitch angle:");
    Serial.println(pitch_angle);
    Serial.print(">roll rate BNO080:");
    Serial.println(BNO080IMU.getGyroY() * 57.29577);
    Serial.print(">roll rate:");
    Serial.println(roll_rate);
    Serial.print(">pitch rate BNO080:");
    Serial.println(BNO080IMU.getGyroX() * 57.29577);
    Serial.print(">pitch rate:");
    Serial.println(pitch_rate);
    Serial.print(">yaw rate BNO080:");
    Serial.println(BNO080IMU.getGyroZ() * 57.29577);
    Serial.print(">yaw rate:");
    Serial.println(yaw_rate);

    return true;
  }
  return false;
}

void scanI2CBus(TwoWire &wire, const char *name)
{
  Serial.print("Scanning ");
  Serial.print(name);
  Serial.println("...");

  for (uint8_t address = 1; address < 127; address++)
  {
    wire.beginTransmission(address);
    if (wire.endTransmission() == 0)
    {
      Serial.print("I2C device found at 0x");
      if (address < 16)
        Serial.print('0');
      Serial.println(address, HEX);
    }
  }
  Serial.println("Scan complete.");
}

void maxLoopTime(int T_us)
{
  while ((micros() - abs_time) < T_us)
  {
    // busy wait to maintain loop rate
  }
}

int x2212ToX2216Signal(int m2_signal)
{
  int desired_rpm = int(-2100 + 2.74 * m2_signal - 6.26 * pow(10, -4) * pow(m2_signal, 2));
  return constrain(int(1028 + 0.334 * desired_rpm + 5.17 * pow(10, -4) * pow(desired_rpm, 2)), motor_min, motor_max);
}

void motorMixing()
{
  float throttle_ratio = float(rx_channels[2] - 1000) / 1000; // between 0 and 1
  M1_output = int(constrain(motor_min + (motor_max - motor_min) * (throttle_ratio - pid_out_pitch_angle - pid_out_roll_angle - pid_out_yaw_rate), motor_min, motor_max));
  M2_output = int(constrain(motor_min + (motor_max - motor_min) * (throttle_ratio + pid_out_pitch_angle - pid_out_roll_angle + pid_out_yaw_rate), motor_min, motor_max));
  M3_output = int(constrain(motor_min + (motor_max - motor_min) * (throttle_ratio - pid_out_pitch_angle + pid_out_roll_angle + pid_out_yaw_rate), motor_min, motor_max));
  M4_output = int(constrain(motor_min + (motor_max - motor_min) * (throttle_ratio + pid_out_pitch_angle + pid_out_roll_angle - pid_out_yaw_rate), motor_min, motor_max));

  enableMotor(1, M1_output);
  enableMotor(2, M2_output);
  enableMotor(3, M3_output);
  enableMotor(4, M4_output);
  /*
    Serial.print(">M1:");
    Serial.println(M1_output);
    Serial.print(">M2:");
    Serial.println(M2_output);
    Serial.print(">M3:");
    Serial.println(M3_output);
    Serial.print(">M4:");
    Serial.println(M4_output);
    */
}

void computeAnglePID()
{

  // Roll
  total_err_roll_angle = total_err_roll_angle + err_roll_angle * dt;
  if (throttle <= motor_min)
  {
    total_err_roll_angle = 0;
  }
  total_err_roll_angle = constrain(total_err_roll_angle, -i_limit, i_limit);
  pid_out_roll_angle = 0.01 * (Kp_roll_angle * err_roll_angle + Ki_roll_angle * total_err_roll_angle - Kd_roll_angle * roll_rate);

  // Pitch
  total_err_pitch_angle = total_err_pitch_angle + err_pitch_angle * dt;
  if (throttle <= motor_min)
  {
    total_err_pitch_angle = 0;
  }
  total_err_pitch_angle = constrain(total_err_pitch_angle, -i_limit, i_limit);
  pid_out_pitch_angle = .01 * (Kp_pitch_angle * err_pitch_angle + Ki_pitch_angle * total_err_pitch_angle - Kd_pitch_angle * pitch_rate);

  // Yaw
  total_err_yaw_rate = total_err_yaw_rate + err_yaw_rate * dt;
  if (throttle <= motor_min)
  {
    total_err_yaw_rate = 0;
  }
  total_err_yaw_rate = constrain(total_err_yaw_rate, -i_limit, i_limit);
  pid_out_yaw_rate = .01 * (Kp_yaw_rate * err_yaw_rate + Ki_yaw_rate * total_err_yaw_rate + Kd_yaw_rate * (err_yaw_rate - prev_err_yaw_rate) / dt); // Scaled by .01 to bring within -1 to 1 range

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

void setVariable(const char *name, float value)
{
  for (int i = 0; varTable[i].name != nullptr; i++)
  {
    if (strcmp(varTable[i].name, name) == 0)
    {
      if (varTable[i].is_float)
      {
        *(float *)varTable[i].ptr = value;
        BTserial.print(name);
        BTserial.print(" was set to: ");
        BTserial.println(value);
      }
      else
      {
        *(int *)varTable[i].ptr = (int)value;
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

void printVariable(const char *name)
{
  for (int i = 0; varTable[i].name != nullptr; i++)
  {
    if (strcmp(varTable[i].name, name) == 0)
    {
      BTserial.print(name);
      BTserial.print(" = ");
      if (varTable[i].is_float)
      {
        BTserial.println(*(float *)varTable[i].ptr);
      }
      else
      {
        BTserial.println(*(int *)varTable[i].ptr);
      }
      return;
    }
  }
  BTserial.print("Unknown variable: ");
  BTserial.println(name);
}

void btComm()
{
  // Static variables keep their data between function calls
  static char buffer[64]; // Array to hold incoming characters
  static byte index = 0;  // Keeps track of our position in the array

  // Read all currently available characters, but DO NOT wait if none are there
  while (BTserial.available() > 0)
  {
    char incomingChar = BTserial.read();

    // 1. Check if the message is finished (Newline character received)
    if (incomingChar == '\n')
    {
      buffer[index] = '\0'; // Add null-terminator so C knows the string is done

      // 2. Parse the completed message
      char *equalsSign = strchr(buffer, '='); // Find the position of '='

      if (equalsSign == nullptr)
      {
        // No '=' found, meaning we are just printing a variable
        // Trim whitespace from buffer
        int len = strlen(buffer);
        while (len > 0 && isspace(buffer[len - 1]))
        {
          buffer[--len] = '\0';
        }
        printVariable(buffer);
      }
      else
      {
        // '=' found, meaning we are setting a variable
        *equalsSign = '\0'; // Replace '=' with '\0' to split the buffer into two strings

        char *name = buffer;             // The first part is the name
        char *valueStr = equalsSign + 1; // The second part is the value
        float value = atof(valueStr);    // Convert C-string to float

        setVariable(name, value);
      }

      // 3. Reset the index so the next message starts at the beginning of the buffer
      index = 0;
    }
    // 4. If it's a normal character, add it to the buffer
    else if (incomingChar != '\r')
    { // Ignore carriage returns
      if (index < 62)
      { // Prevent buffer overflow
        buffer[index] = incomingChar;
        index++;
      }
    }
  }
}

void MPU6050init()
{
// DESCRIPTION: Initialize IMU
/*
 * Don't worry about how this works.
 */
#if defined USE_MPU6050_I2C
  MPU6050_I2C_BUS.begin();
  MPU6050_I2C_BUS.setClock(MPU6050_I2C_CLOCK);
  I2Cdev::setWirePort(MPU6050_I2C_BUS); // Set I2Cdev to use the chosen bus

  scanI2CBus(MPU6050_I2C_BUS, "Wire1");

  mpu6050.initialize();

  uint8_t deviceID = mpu6050.getDeviceID();
  Serial.print("MPU6050 WHO_AM_I raw = 0x");
  Serial.println(deviceID, HEX);

  if (mpu6050.testConnection() == false)
  {
    Serial.println("MPU6050 initialization unsuccessful");
    Serial.println("Possible causes:");
    Serial.println("  1) wrong I2C bus or pins (Teensy4 Wire1 uses SDA1=17, SCL1=16)");
    Serial.println("  2) bad power/GND to the MPU6050");
    Serial.println("  3) broken SDA/SCL wiring or reversed pins");
    Serial.println("  4) MPU6050 address is 0x69 if AD0 is pulled high on your board");
    Serial.println("If you have no device found on Wire1, try lowering clock to 100k and check wiring.");
    while (1)
    {
    }
  }

  // From the reset state all registers should be 0x00, so we should be at
  // max sample rate with digital low pass filter(s) off.  All we need to
  // do is set the desired fullscale ranges
  mpu6050.setFullScaleGyroRange(GYRO_SCALE);
  mpu6050.setFullScaleAccelRange(ACCEL_SCALE);
#endif
}

bool updateMPU6050Data()
{
  // DESCRIPTION: Request full dataset from IMU and LP filter gyro, accelerometer, and magnetometer data
  /*
   * Reads accelerometer, gyro, and magnetometer data from IMU as AccX, AccY, AccZ, GyroX, GyroY, GyroZ, MagX, MagY, MagZ.
   * These values are scaled according to the IMU datasheet to put them into correct units of g's, deg/sec, and uT. A simple first-order
   * low-pass filter is used to get rid of high frequency noise in these raw signals. Generally you want to cut
   * off everything past 80Hz, but if your loop rate is not fast enough, the low pass filter will cause a lag in
   * the readings. The filter parameters B_gyro and B_accel are set to be good for a 2kHz loop rate. Finally,
   * the constant errors found in calculate_IMU_error() on startup are subtracted from the accelerometer and gyro readings.
   */
  int16_t AcX, AcY, AcZ, GyX, GyY, GyZ;
  bool new_data = false;

#if defined USE_MPU6050_I2C
  mpu6050.getMotion6(&AcX, &AcY, &AcZ, &GyX, &GyY, &GyZ);
#endif

  // Accelerometer
  AccX = -AcX / ACCEL_SCALE_FACTOR; // G's
  AccY = -AcY / ACCEL_SCALE_FACTOR;
  AccZ = AcZ / ACCEL_SCALE_FACTOR;
  // Correct the outputs with the calculated error values
  AccX = AccX - AccErrorX;
  AccY = AccY - AccErrorY;
  AccZ = AccZ - AccErrorZ;

  /*
  Serial.print(">raw accel X:");
  Serial.println(AccX);
  Serial.print(">raw accel Y:");
  Serial.println(AccY);
  Serial.print(">raw accel Z:");
  Serial.println(AccZ);
*/

  // LP filter accelerometer data
  AccX = (1.0 - B_accel) * AccX_prev + B_accel * AccX;
  AccY = (1.0 - B_accel) * AccY_prev + B_accel * AccY;
  AccZ = (1.0 - B_accel) * AccZ_prev + B_accel * AccZ;

  if (AccX != AccX_prev || AccY != AccY_prev || AccZ != AccZ_prev)
  {
    new_data = true;
  }

  AccX_prev = AccX;
  AccY_prev = AccY;
  AccZ_prev = AccZ;

  /*
  Serial.print(">LPF accel X:");
  Serial.println(AccX);
  Serial.print(">LPF accel Y:");
  Serial.println(AccY);
  Serial.print(">LPF accel Z:");
  Serial.println(AccZ);
  */

  // Gyro
  GyroX = GyX / GYRO_SCALE_FACTOR; // deg/sec
  GyroY = GyY / GYRO_SCALE_FACTOR;
  GyroZ = GyZ / GYRO_SCALE_FACTOR;
  // Correct the outputs with the calculated error values
  GyroX = GyroX + GyroErrorX;
  GyroY = GyroY + GyroErrorY;
  GyroZ = GyroZ - GyroErrorZ;

  /*
  Serial.print(">raw gyro X:");
  Serial.println(GyroX);
  Serial.print(">raw gyro Y:");
  Serial.println(GyroY);
  Serial.print(">raw gyro Z:");
  Serial.println(GyroZ);
*/

  // LP filter gyro data
  GyroX = (1.0 - B_gyro) * GyroX_prev + B_gyro * GyroX;
  GyroY = (1.0 - B_gyro) * GyroY_prev + B_gyro * GyroY;
  GyroZ = (1.0 - B_gyro) * GyroZ_prev + B_gyro * GyroZ;

  if (new_data == false && (GyroX != GyroX_prev || GyroY != GyroY_prev || GyroZ != GyroZ_prev))
  {
    new_data = true;
  }

  GyroX_prev = GyroX;
  GyroY_prev = GyroY;
  GyroZ_prev = GyroZ;

  /*
    Serial.print(">LPF gyro X:");
    Serial.println(GyroX);
    Serial.print(">LPF gyro Y:");
    Serial.println(GyroY);
    Serial.print(">LPF gyro Z:");
    Serial.println(GyroZ);


    Serial.print(">dt:");
    Serial.println(dt);
  */

  return new_data;
}

void calculate_IMU_error()
{
  // DESCRIPTION: Computes IMU accelerometer and gyro error on startup. Note: vehicle should be powered up on flat surface
  /*
   * Don't worry too much about what this is doing. The error values it computes are applied to the raw gyro and
   * accelerometer values AccX, AccY, AccZ, GyroX, GyroY, GyroZ in updateMPU6050Data(). This eliminates drift in the
   * measurement.
   */
  int16_t AcX, AcY, AcZ, GyX, GyY, GyZ;
  AccErrorX = 0.0;
  AccErrorY = 0.0;
  AccErrorZ = 0.0;
  GyroErrorX = 0.0;
  GyroErrorY = 0.0;
  GyroErrorZ = 0.0;

  // Read IMU values 12000 times
  int c = 0;
  while (c < 12000)
  {
#if defined USE_MPU6050_I2C
    mpu6050.getMotion6(&AcX, &AcY, &AcZ, &GyX, &GyY, &GyZ);
#endif

    AccX = -AcX / ACCEL_SCALE_FACTOR;
    AccY = -AcY / ACCEL_SCALE_FACTOR;
    AccZ = AcZ / ACCEL_SCALE_FACTOR;
    GyroX = -GyX / GYRO_SCALE_FACTOR;
    GyroY = -GyY / GYRO_SCALE_FACTOR;
    GyroZ = GyZ / GYRO_SCALE_FACTOR;

    // Sum all readings
    AccErrorX = AccErrorX + AccX;
    AccErrorY = AccErrorY + AccY;
    AccErrorZ = AccErrorZ + AccZ;
    GyroErrorX = GyroErrorX + GyroX;
    GyroErrorY = GyroErrorY + GyroY;
    GyroErrorZ = GyroErrorZ + GyroZ;
    c++;
  }
  // Divide the sum by 12000 to get the error value
  AccErrorX = AccErrorX / c;
  AccErrorY = AccErrorY / c;
  AccErrorZ = AccErrorZ / c - 1.0;
  GyroErrorX = GyroErrorX / c;
  GyroErrorY = GyroErrorY / c;
  GyroErrorZ = GyroErrorZ / c;

  Serial.print("float AccErrorX = ");
  Serial.print(AccErrorX);
  Serial.println(";");
  Serial.print("float AccErrorY = ");
  Serial.print(AccErrorY);
  Serial.println(";");
  Serial.print("float AccErrorZ = ");
  Serial.print(AccErrorZ);
  Serial.println(";");

  Serial.print("float GyroErrorX = ");
  Serial.print(GyroErrorX);
  Serial.println(";");
  Serial.print("float GyroErrorY = ");
  Serial.print(GyroErrorY);
  Serial.println(";");
  Serial.print("float GyroErrorZ = ");
  Serial.print(GyroErrorZ);
  Serial.println(";");

  Serial.println("Paste these values in user specified variables section and comment out calculate_IMU_error() in void setup.");
}

float invSqrt(float x)
{
  // Fast inverse sqrt for madgwick filter
  /*
  float halfx = 0.5f * x;
  float y = x;
  long i = *(long*)&y;
  i = 0x5f3759df - (i>>1);
  y = *(float*)&i;
  y = y * (1.5f - (halfx * y * y));
  y = y * (1.5f - (halfx * y * y));
  return y;
  */
  /*
  //alternate form:
  unsigned int i = 0x5F1F1412 - (*(unsigned int*)&x >> 1);
  float tmp = *(float*)&i;
  float y = tmp * (1.69000231f - 0.714158168f * x * tmp * tmp);
  return y;
  */
  return 1.0 / sqrtf(x); // Teensy is fast enough to just take the compute penalty lol suck it arduino nano
}

void Madgwick(float gx, float gy, float gz, float ax, float ay, float az, float invSampleFreq)
{
  // DESCRIPTION: Attitude estimation through sensor fusion - 9DOF
  /*
   * This function fuses the accelerometer gyro, and magnetometer readings AccX, AccY, AccZ, GyroX, GyroY, GyroZ, MagX, MagY, and MagZ for attitude estimation.
   * Don't worry about the math. There is a tunable parameter B_madgwick in the user specified variable section which basically
   * adjusts the weight of gyro data in the state estimate. Higher beta leads to noisier estimate, lower
   * beta leads to slower to respond estimate. It is currently tuned for 2kHz loop rate. This function updates the roll_IMU,
   * pitch_IMU, and yaw_IMU variables which are in degrees. If magnetometer data is not available, this function calls Madgwick6DOF() instead.
   */

  // DESCRIPTION: Attitude estimation through sensor fusion - 6DOF
  /*
   * See description of Madgwick() for more information. This is a 6DOF implimentation for when magnetometer data is not
   * available (for example when using the recommended MPU6050 IMU for the default setup).
   */
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

  // Convert gyroscope degrees/sec to radians/sec
  gx *= 0.0174533f;
  gy *= 0.0174533f;
  gz *= 0.0174533f;

  // Rate of change of quaternion from gyroscope
  qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

  // Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)))
  {
    // Normalise accelerometer measurement
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // Auxiliary variables to avoid repeated arithmetic
    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;
    _4q0 = 4.0f * q0;
    _4q1 = 4.0f * q1;
    _4q2 = 4.0f * q2;
    _8q1 = 8.0f * q1;
    _8q2 = 8.0f * q2;
    q0q0 = q0 * q0;
    q1q1 = q1 * q1;
    q2q2 = q2 * q2;
    q3q3 = q3 * q3;

    // Gradient decent algorithm corrective step
    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3); // normalise step magnitude
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;

    // Apply feedback step
    qDot1 -= B_madgwick * s0;
    qDot2 -= B_madgwick * s1;
    qDot3 -= B_madgwick * s2;
    qDot4 -= B_madgwick * s3;
  }

  // Integrate rate of change of quaternion to yield quaternion
  q0 += qDot1 * invSampleFreq;
  q1 += qDot2 * invSampleFreq;
  q2 += qDot3 * invSampleFreq;
  q3 += qDot4 * invSampleFreq;

  // Normalise quaternion
  recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;

  // Compute angles
  roll_angle = -atan2(q0 * q1 + q2 * q3, 0.5f - q1 * q1 - q2 * q2) * 57.29577951;                 // degrees
  pitch_angle = -asin(constrain(-2.0f * (q1 * q3 - q0 * q2), -0.999999, 0.999999)) * 57.29577951; // degrees
  yaw_angle = -atan2(q1 * q2 + q0 * q3, 0.5f - q2 * q2 - q3 * q3) * 57.29577951;                  // degrees, not sure if this one is inverted

  roll_rate = -gx * 57.29577;
  pitch_rate = -gy * 57.29577;
  yaw_rate = -gz * 57.29577;
}

void setup()
{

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

  Serial.begin(115200);
  BTserial.begin(115200);
  Serial.setTimeout(100);
  sbus_rx.Begin();

  // Initialize I2C communication and IMU

  Wire.begin();
  BNO080IMU.begin();
  Wire.setClock(400000);
  BNO080IMU.enableAccelerometer(2);
  BNO080IMU.enableRotationVector(2);
  BNO080IMU.enableGyro(2);

  MPU6050init();

  // Configure the Watchdog Timer for 100 milliseconds
  WDT_timings_t config;
  config.timeout = 100; // 100ms timeout
  watchdog.begin(config);

  // SD Card Initialization

  long startDebug = millis();
  while (!Serial && millis() - startDebug < 3000)
  {
    // Wait up to 3 seconds for PC connection.
    // If on battery, this simply times out and moves on.
  }
  Serial.println("\n--- Teensy Logger Booting ---");

  // IMPORTANT: If your IMUs use SPI, pull their CS pins HIGH here!
  // pinMode(IMU1_CS_PIN, OUTPUT);
  // digitalWrite(IMU1_CS_PIN, HIGH);

  if (!StartSDCard())
  {
    Serial.println("CRITICAL ERROR: SD Card failed to initialize.");
    while (1)
    {
      delay(100); // Silent freeze (Check wiring or SPI conflicts)
    }
  }

  setSyncProvider(getTeensy3Time);

  // Open file with Smart Naming
  char *name = NewFileName();
  adcFile = SD.open(name, FILE_WRITE);

  if (adcFile)
  {
    Serial.printf("Successfully opened: %s\n", name);
  }
  else
  {
    Serial.println("CRITICAL ERROR: Could not create file on SD.");
  }

  samplecount = 0;
  bufferindex = 0;
  overflows = 0;

  adcptr = &buffer1[0];
  sdptr = NULL;

  Serial.println("Starting Data Logging...");
  CollectionTimer.begin(ADC_ISR, 1000000 / SAMPRATE);

  delay(10000);

  prev_time = micros();
  last_received_signal = prev_time;
}

void loop()
{
  abs_time = micros();
  watchdog.feed();
  updateRXData();
  if (updateMPU6050Data())
  {
    current_time = micros();
    dt = (current_time - prev_time) / 1000000.0f;
    prev_time = current_time;

    Madgwick(-GyroX, GyroY, -GyroZ, -AccX, AccY, AccZ, dt);

    // Send AccX over Bluetooth as raw bytes

    union
    {
      float value;
      uint8_t bytes[4];
    } accData;

    // 2. Put your reading into the union
    accData.value = AccX;

    // 3. Send the Sync Byte (0xA5) so Python knows a new float is starting
    BTserial.write(0xA5);

    // 4. Send the 4 raw memory bytes directly over Bluetooth
    BTserial.write(accData.bytes, 4);

    // Perform SDFT on AccX
    /*
        static float accX_mean = 0.0f;
        const float ALPHA = 0.005f; // Adjust between 0.01 and 0.001

        // Continuously find the slow-moving average (gravity/tilt)
        accX_mean = (ALPHA * AccX) + ((1.0f - ALPHA) * accX_mean);

        // Subtract the average from the raw reading to get ONLY the vibrations
        float accX_vibrations = AccX - accX_mean;
    */
    enough_samples = dft.update(AccX);
    if (enough_samples)
    {
      max_magnitude = 0.0f;
      peak_bin = 0;
      for (int k = 0; k <= 255; k++)
      {
        // The dft.dft array contains the results as complex numbers
        std::complex<float> bin_val = dft.dft[k];

        // Calculate the magnitude (amplitude) of the current frequency bin
        float magnitude = std::abs(bin_val);

        if (magnitude > max_magnitude)
        {
          max_magnitude = magnitude;
          peak_bin = k;
        }
      }
      float peak_frequency = peak_bin * (1000.0f / 512.0f);
    }

    // Print the DFT results to Serial for visualization in Arduino Serial Plotter
    /*
    display_counter++;
    if (Serial && display_counter >= 50)
    {
      display_counter = 0;
      for (int k = 0; k <= 255; k++)
      {
        float magnitude = std::abs(dft.dft[k]);
        float current_freq = k * (1000.0f / 512.0f);
        
        Serial.print(">AccX DFT:");
        Serial.print(current_freq, 1);
        Serial.print(":");
        Serial.println(magnitude, 3);
        
      }
    }
    */

    // updateBNO080Data();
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
  CheckFileState();
  maxLoopTime(1000); // Do not exceed 2000Hz, all filter parameters tuned to 2000Hz by default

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
