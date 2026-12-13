#include <Arduino.h>
#include <SimpleFOC.h>
#include <Wire.h>
#include <SPI.h>

// --- BOARD PINS ---
#define LED_BLUE_PIN PD15 // LD6 blue user LED on STM32F411E-DISCO

// --- IMU REGISTERS ---
#define LSM303_ADDR 0x19
#define CTRL_REG1_A 0x20
#define OUT_X_L_A   0x28
#define GYRO_CS_PIN PE3
#define GYRO_CTRL1  0x20
#define GYRO_OUT_Z  0x2C

// --- ENCODER PINS & SPI (SWAPPED AS TESTED) ---
#define CSN_1 PB12 // left
#define CSN_2 PB10 // right
SPIClass SPI_2(PB15, PB14, PB13);

// --- MOTOR SETTINGS ---
BLDCMotor motor1 = BLDCMotor(7);
BLDCDriver3PWM driver1 = BLDCDriver3PWM(PA1, PA2, PA3, PE7);

BLDCMotor motor2 = BLDCMotor(7);
// pins changed to prevent voltage stolen by LEDs on PD12 and PD13
BLDCDriver3PWM driver2 = BLDCDriver3PWM(PE9, PE11, PE13, PE15);

// --- INNER LOOP: DIRECT PD ON ANGLE + GYRO RATE ---
float Kp_stb = 40.0f;       // typical working range: ~35 - 60 [V/rad]
float Kd_stb = 1.5f;        // increase in 0.5 steps (aim for ~1.5 - 4.0) [V/(rad/s)]
float pitch_offset = 0.02f;  // mechanical CoM zero offset [rad]
const float MAX_VOLTAGE = 8.0f;

// --- OUTER LOOP: WHEEL VELOCITY [rad/s] -> TARGET PITCH [rad] ---
// Step 1 (PD tuning + WheelVel sign check): keep P=0, I=0
// Step 2 (stop runaway drift): set e.g. P=0.01f, I=0.0f
// Step 3 (hold position): add I=0.005f
PIDController pid_vel(0.01f, 0.0f, 0.0f, 1000.0f, 0.15f); // limit +-0.15 rad (~8.5 deg)
LowPassFilter lpf_vel(0.08f);
float target_vel = 0.0f;

// --- IMU VARIABLES ---
float roll_angle = 0.0f;
float gyro_bias = 0.0f;
unsigned long last_imu_time = 0;

void initEncoders() {
  pinMode(CSN_1, OUTPUT); digitalWrite(CSN_1, HIGH);
  pinMode(CSN_2, OUTPUT); digitalWrite(CSN_2, HIGH);
  SPI_2.begin();
  SPI_2.beginTransaction(SPISettings(500000, MSBFIRST, SPI_MODE1));
}

float readEnc1() {
  digitalWrite(CSN_2, HIGH);
  digitalWrite(CSN_1, LOW);
  uint16_t raw = SPI_2.transfer16(0xFFFF);
  digitalWrite(CSN_1, HIGH);
  return ((raw & 0x3FFF) / 16384.0f) * _2PI;
}

float readEnc2() {
  digitalWrite(CSN_1, HIGH);
  digitalWrite(CSN_2, LOW);
  uint16_t raw = SPI_2.transfer16(0xFFFF);
  digitalWrite(CSN_2, HIGH);
  return ((raw & 0x3FFF) / 16384.0f) * _2PI;
}

GenericSensor sensor1(readEnc1, initEncoders);
GenericSensor sensor2(readEnc2, initEncoders);

void setup() {
  pinMode(LED_BLUE_PIN, OUTPUT);
  digitalWrite(LED_BLUE_PIN, LOW);

  Serial.begin(115200);
  delay(2000);

  SimpleFOCDebug::enable(&Serial);

  sensor1.init();
  sensor2.init();

  Serial.println("Configuring IMU...");
  Wire.setSDA(PB9); Wire.setSCL(PB6);
  Wire.setClock(400000); Wire.begin();

  Wire.beginTransmission(LSM303_ADDR);
  Wire.write(CTRL_REG1_A); Wire.write(0x57); Wire.endTransmission();

  pinMode(GYRO_CS_PIN, OUTPUT); digitalWrite(GYRO_CS_PIN, HIGH);
  SPI.setSCLK(PA5); SPI.setMISO(PA6); SPI.setMOSI(PA7);
  SPI.begin();

  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(GYRO_CS_PIN, LOW);
  SPI.transfer(GYRO_CTRL1); SPI.transfer(0x8F); // 380/400 Hz ODR
  digitalWrite(GYRO_CS_PIN, HIGH);
  SPI.endTransaction();

  Serial.println("Calibrating Gyroscope... DO NOT MOVE ROBOT");
  long gyro_sum = 0;
  for (int i = 0; i < 500; i++) {
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(GYRO_CS_PIN, LOW);
    SPI.transfer(GYRO_OUT_Z | 0xC0);
    SPI.transfer(0x00); SPI.transfer(0x00);
    gyro_sum += (int16_t)(SPI.transfer(0x00) | (SPI.transfer(0x00) << 8));
    SPI.transfer(0x00); SPI.transfer(0x00);
    digitalWrite(GYRO_CS_PIN, HIGH);
    SPI.endTransaction();
    delay(2);
  }
  gyro_bias = (float)gyro_sum / 500.0f;

  Serial.println("Configuring FOC...");
  driver1.voltage_power_supply = 12.0f; driver1.init();
  motor1.linkDriver(&driver1); motor1.linkSensor(&sensor1);

  driver2.voltage_power_supply = 12.0f; driver2.init();
  motor2.linkDriver(&driver2); motor2.linkSensor(&sensor2);

  motor1.controller = MotionControlType::torque;
  motor1.torque_controller = TorqueControlType::voltage;
  motor1.voltage_sensor_align = 2.0f;
  motor1.voltage_limit = MAX_VOLTAGE;

  motor2.controller = MotionControlType::torque;
  motor2.torque_controller = TorqueControlType::voltage;
  motor2.voltage_sensor_align = 2.0f;
  motor2.voltage_limit = MAX_VOLTAGE;

  // Hardcoded FOC calibration (re-run calibration if magnets/encoders are ever moved)
  motor1.sensor_direction = Direction::CCW;
  motor1.zero_electric_angle = 5.06f;

  motor2.sensor_direction = Direction::CCW;
  motor2.zero_electric_angle = 3.45f;

  Serial.println("--- INITIALIZING MOTORS (SKIPPING ALIGNMENT) ---");
  motor1.init();
  motor1.initFOC();

  motor2.init();
  motor2.initFOC();

  // Initialize roll_angle from accelerometer so safety cutout engages immediately if lying flat
  Wire.beginTransmission(LSM303_ADDR);
  Wire.write(OUT_X_L_A | 0x80);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)LSM303_ADDR, (uint8_t)6);
  if (Wire.available() == 6) {
    Wire.read(); Wire.read();
    int16_t ay = Wire.read() | (Wire.read() << 8);
    int16_t az = Wire.read() | (Wire.read() << 8);
    roll_angle = atan2(-ay, -az);
  }

  // Turn on blue onboard LED (PD15) when calibration is done and robot is ready to lift
  digitalWrite(LED_BLUE_PIN, HIGH);

  last_imu_time = micros();
  Serial.println("GO!");
}

void loop() {
  motor1.loopFOC();
  motor2.loopFOC();

  unsigned long current_time = micros();
  if (current_time - last_imu_time >= 4000) {
    float dt = (current_time - last_imu_time) / 1000000.0f;
    last_imu_time = current_time;

    // --- IMU READ ---
    Wire.beginTransmission(LSM303_ADDR);
    Wire.write(OUT_X_L_A | 0x80);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)LSM303_ADDR, (uint8_t)6);
    int16_t ay = 0, az = 0;
    if (Wire.available() == 6) {
      Wire.read(); Wire.read();
      ay = Wire.read() | (Wire.read() << 8);
      az = Wire.read() | (Wire.read() << 8);
    }

    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(GYRO_CS_PIN, LOW);
    SPI.transfer(GYRO_OUT_Z | 0xC0);
    SPI.transfer(0x00); SPI.transfer(0x00);
    int16_t gy = SPI.transfer(0x00) | (SPI.transfer(0x00) << 8);
    SPI.transfer(0x00); SPI.transfer(0x00);
    digitalWrite(GYRO_CS_PIN, HIGH);
    SPI.endTransaction();

    // --- IMU MATH ---
    float accel_roll = atan2(-ay, -az);
    float gyro_rate = (gy - gyro_bias) * 0.00875f * _PI / 180.0f;

    // 0.99/0.01 at 250 Hz reduces linear acceleration coupling vs 0.98/0.02
    roll_angle = 0.99f * (roll_angle + gyro_rate * dt) + 0.01f * accel_roll;

    // --- OUTER LOOP (VELOCITY PI -> TARGET PITCH) ---
    // motor1 gets -U, motor2 gets +U, so (-v1 + v2)/2 matches +roll_angle direction
    float wheel_vel = lpf_vel((-motor1.shaft_velocity + motor2.shaft_velocity) * 0.5f);
    float target_pitch = pitch_offset + pid_vel(target_vel - wheel_vel);

    // --- INNER LOOP (DIRECT PD) ---
    float control_voltage = Kp_stb * (roll_angle - target_pitch) + Kd_stb * gyro_rate;
    control_voltage = constrain(control_voltage, -MAX_VOLTAGE, MAX_VOLTAGE);

    // --- ARMING & SAFETY CUTOUT ---
    static bool armed = false;
    if (!armed && fabs(roll_angle - pitch_offset) < 0.15f) {
      armed = true;
      pid_vel.reset();
    } else if (armed && fabs(roll_angle) > 0.8f) {
      armed = false;
      pid_vel.reset();
    }

    if (!armed) {
      control_voltage = 0.0f;
    }

    motor1.move(-control_voltage);
    motor2.move(control_voltage);

    // --- TELEPLOT DIAGNOSTICS (20 Hz, uncomment for testing) ---
    // static unsigned long last_print = 0;
    // if (millis() - last_print >= 50) {
    //   last_print = millis();
    //   Serial.print(">Pitch:");       Serial.println(roll_angle);
    //   Serial.print(">TargetPitch:"); Serial.println(target_pitch);
    //   Serial.print(">WheelVel:");    Serial.println(wheel_vel);
    //   Serial.print(">Voltage:");     Serial.println(control_voltage);
    // }
  }
}