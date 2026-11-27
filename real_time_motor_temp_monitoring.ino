#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>
#include <math.h>

// ========================================
// LCD
// ========================================
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ========================================
// MPU-6500
// ========================================
#define MPU_ADDR_1 0x68
#define MPU_ADDR_2 0x69

#define WHO_AM_I_REG 0x75
#define PWR_MGMT_1   0x6B
#define ACCEL_CONFIG 0x1C
#define GYRO_CONFIG  0x1B
#define CONFIG_REG   0x1A
#define SMPLRT_DIV   0x19
#define ACCEL_XOUT_H 0x3B

uint8_t mpuAddress = 0;
bool mpuOK = false;
bool mpuReadOK = false;

float accelX = 0;
float accelY = 0;
float accelZ = 0;
float accelerationMagnitude = 0;
float mpuTemperature = 0;

unsigned long movementUntil = 0;
bool movementDetected = false;

const float MOVEMENT_LIMIT = 2.5;

// ========================================
// DHT11
// ========================================
#define DHTPIN 4
#define DHTTYPE DHT11

DHT dht(DHTPIN, DHTTYPE);

float temperature = NAN;
float humidity = NAN;

// ========================================
// ACS712 CURRENT SENSOR
// Default: ACS712 20A
// ========================================
#define ACS_PIN 34

const float ACS_SENSITIVITY = 100.0;
// 5A version  = 185.0 mV/A
// 20A version = 100.0 mV/A
// 30A version = 66.0 mV/A

float currentZeroSensorMv = 0;
float currentA = 0;

// ========================================
// 0-25V DC VOLTAGE SENSOR
// ========================================
#define VOLTAGE_PIN 35

// Built-in sensor divider approximately 5:1
// Additional external 10k/10k divider = 2:1
// Overall multiplier approximately 10
const float VOLTAGE_FACTOR = 10.0;

float voltageV = 0;

// ========================================
// LEDs AND BUZZER
// ========================================
#define GREEN_LED 23
#define RED_LED 19
#define BUZZER_PIN 18

// Use transistor driver for the 5V buzzer.

// ========================================
// L298N MOTOR DRIVER
// ========================================
#define MOTOR_EN 27
#define MOTOR_IN1 25
#define MOTOR_IN2 26

const int MOTOR_SPEED = 180;  // 0 to 255

bool motorRunning = false;

// ========================================
// ALERT SETTINGS
// ========================================
const float TEMP_LIMIT = 35.0;
const float HUMIDITY_LIMIT = 85.0;
const float CURRENT_LIMIT_A = 2.0;

bool alert = false;
bool overcurrentLatched = false;

// ========================================
// TIMERS
// ========================================
unsigned long lastMPURead = 0;
unsigned long lastDHTRead = 0;
unsigned long lastElectricalRead = 0;
unsigned long lastLCDUpdate = 0;
unsigned long lastSerialUpdate = 0;

int displayPage = 0;

// ========================================
// MPU-6500 REGISTER FUNCTIONS
// ========================================
bool readMPURegister(
  uint8_t address,
  uint8_t reg,
  uint8_t &value
) {
  Wire.beginTransmission(address);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(address, (uint8_t)1) != 1) {
    return false;
  }

  value = Wire.read();
  return true;
}

bool writeMPURegister(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

// ========================================
// INITIALIZE MPU-6500
// ========================================
bool initializeMPU() {

  uint8_t identity = 0;

  uint8_t addresses[] = {
    MPU_ADDR_1,
    MPU_ADDR_2
  };

  for (int i = 0; i < 2; i++) {

    if (readMPURegister(
      addresses[i],
      WHO_AM_I_REG,
      identity
    )) {

      if (identity == 0x70) {

        mpuAddress = addresses[i];

        Serial.print("MPU-6500 found at 0x");
        Serial.println(mpuAddress, HEX);

        break;
      }
    }
  }

  if (mpuAddress == 0) {

    Serial.println("MPU-6500 NOT DETECTED");
    return false;
  }

  // Wake up MPU-6500
  if (!writeMPURegister(PWR_MGMT_1, 0x00))
    return false;

  delay(100);

  // Accelerometer +/- 2g
  writeMPURegister(ACCEL_CONFIG, 0x00);

  // Gyroscope +/- 250 degrees/sec
  writeMPURegister(GYRO_CONFIG, 0x00);

  // Digital low-pass filter
  writeMPURegister(CONFIG_REG, 0x03);

  // Sample rate approximately 100 Hz
  writeMPURegister(SMPLRT_DIV, 0x09);

  delay(100);

  Serial.println("MPU-6500 initialized successfully");

  return true;
}

// ========================================
// READ MPU-6500 DATA
// ========================================
bool readMPUData() {

  uint8_t data[14];

  Wire.beginTransmission(mpuAddress);
  Wire.write(ACCEL_XOUT_H);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(mpuAddress, (uint8_t)14) != 14) {
    return false;
  }

  for (int i = 0; i < 14; i++) {

    if (!Wire.available()) {
      return false;
    }

    data[i] = Wire.read();
  }

  int16_t axRaw =
    (int16_t)(((uint16_t)data[0] << 8) | data[1]);

  int16_t ayRaw =
    (int16_t)(((uint16_t)data[2] << 8) | data[3]);

  int16_t azRaw =
    (int16_t)(((uint16_t)data[4] << 8) | data[5]);

  int16_t tempRaw =
    (int16_t)(((uint16_t)data[6] << 8) | data[7]);

  // +/- 2g scale: 16384 LSB/g
  accelX = (axRaw / 16384.0) * 9.80665;
  accelY = (ayRaw / 16384.0) * 9.80665;
  accelZ = (azRaw / 16384.0) * 9.80665;

  accelerationMagnitude = sqrt(
    accelX * accelX +
    accelY * accelY +
    accelZ * accelZ
  );

  // MPU-6500 temperature conversion
  mpuTemperature = (tempRaw / 333.87) + 21.0;

  return true;
}

// ========================================
// AVERAGE ADC VOLTAGE
// ========================================
float readAverageMilliVolts(int pin, int samples) {

  uint32_t total = 0;

  for (int i = 0; i < samples; i++) {

    total += analogReadMilliVolts(pin);

    delayMicroseconds(1000);
  }

  return total / (float)samples;
}

// ========================================
// ACS712 CALIBRATION
// Motor must be OFF.
// ========================================
void calibrateCurrentSensor() {

  Serial.println("Calibrating ACS712...");

  motorStop();

  delay(500);

  float adcMv = readAverageMilliVolts(ACS_PIN, 200);

  // External 10k/10k divider correction
  currentZeroSensorMv = adcMv * 2.0;

  Serial.print("Current zero reference: ");
  Serial.print(currentZeroSensorMv);
  Serial.println(" mV");
}

// ========================================
// READ DC CURRENT
// ========================================
float readCurrent() {

  float adcMv = readAverageMilliVolts(ACS_PIN, 100);

  // Correct the external 1:2 voltage divider
  float sensorMv = adcMv * 2.0;

  float differenceMv =
    sensorMv - currentZeroSensorMv;

  float result =
    fabs(differenceMv) / ACS_SENSITIVITY;

  if (result < 0.05) {
    result = 0;
  }

  return result;
}

// ========================================
// READ DC VOLTAGE
// ========================================
float readVoltage() {

  float adcMv =
    readAverageMilliVolts(VOLTAGE_PIN, 20);

  return (adcMv / 1000.0) * VOLTAGE_FACTOR;
}

// ========================================
// MOTOR CONTROL
// ========================================
void motorStart() {

  digitalWrite(MOTOR_IN1, HIGH);
  digitalWrite(MOTOR_IN2, LOW);

  analogWrite(MOTOR_EN, MOTOR_SPEED);

  motorRunning = true;
}

void motorStop() {

  analogWrite(MOTOR_EN, 0);

  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);

  motorRunning = false;
}

// ========================================
// BUZZER AND LED ALERT
// ========================================
void updateOutputs() {

  if (alert) {

    motorStop();

    digitalWrite(RED_LED, HIGH);
    digitalWrite(GREEN_LED, LOW);

    digitalWrite(BUZZER_PIN, HIGH);
  }

  else {

    motorStart();

    digitalWrite(RED_LED, LOW);
    digitalWrite(GREEN_LED, HIGH);

    digitalWrite(BUZZER_PIN, LOW);
  }
}

// ========================================
// LCD DISPLAY
// ========================================
void displayLCD() {

  lcd.clear();

  if (displayPage == 0) {

    lcd.setCursor(0, 0);
    lcd.print("Voltage:");
    lcd.print(voltageV, 1);
    lcd.print("V");

    lcd.setCursor(0, 1);
    lcd.print("Current:");
    lcd.print(currentA, 2);
    lcd.print("A");
  }

  else if (displayPage == 1) {

    lcd.setCursor(0, 0);
    lcd.print("Temp:");

    if (isnan(temperature)) {
      lcd.print("ERROR");
    } else {
      lcd.print(temperature, 1);
      lcd.print(" C");
    }

    lcd.setCursor(0, 1);
    lcd.print("Humidity:");

    if (isnan(humidity)) {
      lcd.print("ERROR");
    } else {
      lcd.print(humidity, 1);
      lcd.print("%");
    }
  }

  else if (displayPage == 2) {

    lcd.setCursor(0, 0);
    lcd.print("MPU6500:");

    lcd.print(mpuReadOK ? "OK" : "ERROR");

    lcd.setCursor(0, 1);
    lcd.print("Movement:");

    lcd.print(movementDetected ? "YES" : "NO");
  }

  else {

    lcd.setCursor(0, 0);
    lcd.print("Motor:");

    lcd.print(motorRunning ? "ON" : "OFF");

    lcd.setCursor(0, 1);

    lcd.print(alert ? "ALERT DETECTED" : "SYSTEM NORMAL");
  }

  displayPage = (displayPage + 1) % 4;
}

// ========================================
// SETUP
// ========================================
void setup() {

  Serial.begin(115200);

  // I2C
  Wire.begin(21, 22);
  Wire.setClock(100000);

  // Output pins
  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  pinMode(MOTOR_EN, OUTPUT);
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);

  pinMode(ACS_PIN, INPUT);
  pinMode(VOLTAGE_PIN, INPUT);

  analogReadResolution(12);

  analogSetPinAttenuation(ACS_PIN, ADC_11db);
  analogSetPinAttenuation(VOLTAGE_PIN, ADC_11db);

  motorStop();

  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(RED_LED, LOW);
  digitalWrite(GREEN_LED, LOW);

  // LCD
  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("SYSTEM STARTING");

  delay(1000);

  // DHT
  dht.begin();

  // MPU-6500
  mpuOK = initializeMPU();

  // ACS712 calibration
  calibrateCurrentSensor();

  Serial.println("==========================");
  Serial.println("IOT MONITORING SYSTEM");
  Serial.println("==========================");

  if (mpuOK) {
    Serial.println("MPU6500: READY");
  } else {
    Serial.println("MPU6500: ERROR");
  }
}

// ========================================
// MAIN LOOP
// ========================================
void loop() {

  unsigned long now = millis();

  // --------------------------------------
  // Read MPU6500 every 20 milliseconds
  // --------------------------------------
  if (now - lastMPURead >= 20) {

    lastMPURead = now;

    if (mpuOK) {

      mpuReadOK = readMPUData();

      if (mpuReadOK) {

        if (fabs(accelerationMagnitude - 9.80665)
            > MOVEMENT_LIMIT) {

          movementUntil = now + 1500;
        }
      }
    }
  }

  movementDetected = (now < movementUntil);

  // --------------------------------------
  // Read DHT11 every 2 seconds
  // --------------------------------------
  if (now - lastDHTRead >= 2000) {

    lastDHTRead = now;

    temperature = dht.readTemperature();
    humidity = dht.readHumidity();
  }

  // --------------------------------------
  // Read voltage and current every 500ms
  // --------------------------------------
  if (now - lastElectricalRead >= 500) {

    lastElectricalRead = now;

    voltageV = readVoltage();
    currentA = readCurrent();

    // Overcurrent protection remains latched
    if (currentA > CURRENT_LIMIT_A) {

      overcurrentLatched = true;

      Serial.println("OVERCURRENT! MOTOR STOPPED");
    }
  }

  // --------------------------------------
  // ALERT CONDITIONS
  // --------------------------------------
  bool dhtOK =
    !isnan(temperature) &&
    !isnan(humidity);

  bool sensorFault =
    !mpuOK || !mpuReadOK || !dhtOK;

  alert = false;

  // Stop motor if a required sensor fails
  if (sensorFault) {
    alert = true;
  }

  if (!isnan(temperature) && temperature > TEMP_LIMIT) {
    alert = true;
  }

  if (!isnan(humidity) && humidity > HUMIDITY_LIMIT) {
    alert = true;
  }

  if (movementDetected) {
    alert = true;
  }

  if (overcurrentLatched) {
    alert = true;
  }

  // --------------------------------------
  // UPDATE MOTOR, LED AND BUZZER
  // --------------------------------------
  updateOutputs();

  // --------------------------------------
  // LCD UPDATE
  // --------------------------------------
  if (now - lastLCDUpdate >= 2000) {

    lastLCDUpdate = now;

    displayLCD();
  }

  // --------------------------------------
  // SERIAL MONITOR
  // --------------------------------------
  if (now - lastSerialUpdate >= 1000) {

    lastSerialUpdate = now;

    Serial.println("\n===== SYSTEM DATA =====");

    Serial.print("Voltage: ");
    Serial.print(voltageV, 2);
    Serial.println(" V");

    Serial.print("Current: ");
    Serial.print(currentA, 2);
    Serial.println(" A");

    Serial.print("Temperature: ");
    Serial.println(temperature);

    Serial.print("Humidity: ");
    Serial.println(humidity);

    Serial.print("MPU6500: ");
    Serial.println(mpuReadOK ? "OK" : "ERROR");

    Serial.print("Acceleration: ");
    Serial.print(accelerationMagnitude, 2);
    Serial.println(" m/s^2");

    Serial.print("Movement: ");
    Serial.println(movementDetected ? "YES" : "NO");

    Serial.print("Motor: ");
    Serial.println(motorRunning ? "ON" : "OFF");

    Serial.print("Alert: ");
    Serial.println(alert ? "YES" : "NO");

    Serial.println("=======================");
  }
}