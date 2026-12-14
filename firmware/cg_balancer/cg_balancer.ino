/*
 * Automated Aircraft Center of Gravity (CG) Balancing System
 * Science Fair Firmware for ESP32 / Arduino Uno / Nano
 *
 * Reads MPU6050 IMU tilt via I2C, fuses accel + gyro with a complementary filter,
 * executes PID (or Bang-Bang) control to pump fluid between chambers via L298N,
 * and streams JSON telemetry + accepts interactive Serial commands.
 */

#include <Wire.h>
#include "config.h"
#include "pid_controller.h"
#include "cg_estimator.h"

// ============================================================================
// MPU6050 REGISTERS
// ============================================================================
constexpr uint8_t MPU6050_ADDR      = 0x68;
constexpr uint8_t REG_CONFIG        = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG   = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG  = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H  = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1    = 0x6B;

// ============================================================================
// GLOBAL STATE
// ============================================================================
BalanceController pitchCtrl(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD,
                            DEFAULT_DEADBAND_DEG, INTEGRAL_MAX_LIMIT);
BalanceController rollCtrl(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD,
                           DEFAULT_DEADBAND_DEG, INTEGRAL_MAX_LIMIT);
TankSystem tanks;

bool imuConnected = false;
float pitchDeg = 0.0f;
float rollDeg  = 0.0f;
float pitchOffsetDeg = 0.0f;
float rollOffsetDeg  = 0.0f;
float gyroPitchOffsetDps = 0.0f;
float gyroRollOffsetDps  = 0.0f;

float targetPitchDeg = 0.0f;
float targetRollDeg  = 0.0f;

float activePitchFlowMlS = 0.0f;
float activeRollFlowMlS  = 0.0f;
bool watchdogTripped = false;
unsigned long pumpActiveStartMs = 0;

// Manual software transfer queue (mL) for interactive Serial/Web commands
float manualTransferPitchRemainingMl = 0.0f;

unsigned long lastImuMs = 0;
unsigned long lastCtrlMs = 0;
unsigned long lastTelemetryMs = 0;
int lastModeSwitchState = HIGH;

String serialBuffer;

// ============================================================================
// MPU6050 LOW-LEVEL I2C HELPERS
// ============================================================================
bool initMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_PWR_MGMT_1);
  Wire.write(0x00);  // Wake up MPU6050
  if (Wire.endTransmission(true) != 0) {
    return false;
  }

  // Enable ~44 Hz Digital Low Pass Filter to reject pump vibration
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_CONFIG);
  Wire.write(0x03);
  Wire.endTransmission(true);

  // Gyro +/- 250 deg/s
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_GYRO_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Accel +/- 2g
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_ACCEL_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission(true);

  return true;
}

bool readRawMPU6050(float &axG, float &ayG, float &azG,
                    float &gxDps, float &gyDps) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom(MPU6050_ADDR, (uint8_t)14, (uint8_t)true);
  if (received < 14) return false;

  int16_t rawAx = (Wire.read() << 8) | Wire.read();
  int16_t rawAy = (Wire.read() << 8) | Wire.read();
  int16_t rawAz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();  // Skip temperature bytes
  int16_t rawGx = (Wire.read() << 8) | Wire.read();
  int16_t rawGy = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();  // Skip Z gyro

  axG   = rawAx / 16384.0f;
  ayG   = rawAy / 16384.0f;
  azG   = rawAz / 16384.0f;
  gxDps = rawGx / 131.0f;
  gyDps = rawGy / 131.0f;
  return true;
}

void calibrateIMU() {
  if (!imuConnected) return;

  const int samples = 150;
  double sumPitch = 0.0;
  double sumRoll  = 0.0;
  double sumGx    = 0.0;
  double sumGy    = 0.0;
  int valid       = 0;

  for (int i = 0; i < samples; i++) {
    float ax, ay, az, gx, gy;
    if (readRawMPU6050(ax, ay, az, gx, gy)) {
      float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
      float accRoll  = atan2f(ay, az) * RAD_TO_DEG;
      if (INVERT_PITCH_SENSOR) accPitch = -accPitch;
      if (INVERT_ROLL_SENSOR)  accRoll  = -accRoll;
      sumPitch += accPitch;
      sumRoll  += accRoll;
      sumGx    += gx;
      sumGy    += gy;
      valid++;
    }
    delay(5);
  }

  if (valid > 0) {
    pitchOffsetDeg = (float)(sumPitch / valid);
    rollOffsetDeg  = (float)(sumRoll / valid);
    gyroRollOffsetDps  = (float)(sumGx / valid);
    gyroPitchOffsetDps = (float)(sumGy / valid);
    pitchDeg = 0.0f;
    rollDeg  = 0.0f;
    pitchCtrl.reset();
    rollCtrl.reset();
  }
}

void updateIMU(float dtSec) {
  if (!imuConnected) return;
  float ax, ay, az, gx, gy;
  if (!readRawMPU6050(ax, ay, az, gx, gy)) return;

  float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  float accRoll  = atan2f(ay, az) * RAD_TO_DEG;
  float ratePitch = gy - gyroPitchOffsetDps;
  float rateRoll  = gx - gyroRollOffsetDps;

  if (INVERT_PITCH_SENSOR) {
    accPitch  = -accPitch;
    ratePitch = -ratePitch;
  }
  if (INVERT_ROLL_SENSOR) {
    accRoll  = -accRoll;
    rateRoll = -rateRoll;
  }

  accPitch -= pitchOffsetDeg;
  accRoll  -= rollOffsetDeg;

  pitchDeg = COMPLEMENTARY_ALPHA * (pitchDeg + ratePitch * dtSec) +
             (1.0f - COMPLEMENTARY_ALPHA) * accPitch;
  rollDeg  = COMPLEMENTARY_ALPHA * (rollDeg + rateRoll * dtSec) +
             (1.0f - COMPLEMENTARY_ALPHA) * accRoll;
}

// ============================================================================
// PUMP MOTOR DRIVER
// ============================================================================
float driveHBridge(int pinPwm, int pinIn1, int pinIn2,
                   float normalizedCmd, bool invertDir, bool allowed) {
  if (!allowed || fabsf(normalizedCmd) < 0.02f) {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, LOW);
    analogWrite(pinPwm, 0);
    return 0.0f;
  }

  float cmd = constrain(normalizedCmd, -1.0f, 1.0f);
  bool positiveFlow = (cmd > 0.0f);
  bool hwDir = invertDir ? !positiveFlow : positiveFlow;

  digitalWrite(pinIn1, hwDir ? HIGH : LOW);
  digitalWrite(pinIn2, hwDir ? LOW : HIGH);

  int pwm = PUMP_MIN_PWM + (int)(fabsf(cmd) * (255 - PUMP_MIN_PWM));
  pwm = constrain(pwm, 0, 255);
  analogWrite(pinPwm, pwm);

  // Return estimated physical flow rate (mL/s)
  return cmd * PUMP_MAX_FLOW_ML_S;
}

void stopAllPumps() {
  driveHBridge(PIN_PUMP_PITCH_PWM, PIN_PUMP_PITCH_IN1, PIN_PUMP_PITCH_IN2,
               0.0f, INVERT_PITCH_PUMP, false);
  if (NUM_AXES == 2) {
    driveHBridge(PIN_PUMP_ROLL_PWM, PIN_PUMP_ROLL_IN1, PIN_PUMP_ROLL_IN2,
                 0.0f, INVERT_ROLL_PUMP, false);
  }
  activePitchFlowMlS = 0.0f;
  activeRollFlowMlS  = 0.0f;
}

// ============================================================================
// SERIAL COMMAND PARSER
// ============================================================================
const char* modeName(ControlMode m) {
  switch (m) {
    case ControlMode::PID_AUTO:  return "PID";
    case ControlMode::BANG_BANG: return "BANGBANG";
    default:                     return "MANUAL";
  }
}

void handleSerialCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  String upper = line;
  upper.toUpperCase();

  if (upper == "CALIBRATE") {
    calibrateIMU();
    Serial.println(F("{\"event\":\"calibrated\"}"));
  } else if (upper == "AUTO ON" || upper == "MODE PID") {
    watchdogTripped = false;
    pitchCtrl.mode = ControlMode::PID_AUTO;
    rollCtrl.mode  = ControlMode::PID_AUTO;
    pitchCtrl.reset();
    rollCtrl.reset();
  } else if (upper == "MODE BANGBANG") {
    watchdogTripped = false;
    pitchCtrl.mode = ControlMode::BANG_BANG;
    rollCtrl.mode  = ControlMode::BANG_BANG;
    pitchCtrl.reset();
    rollCtrl.reset();
  } else if (upper == "AUTO OFF" || upper == "MODE MANUAL" || upper == "STOP") {
    pitchCtrl.mode = ControlMode::MANUAL;
    rollCtrl.mode  = ControlMode::MANUAL;
    manualTransferPitchRemainingMl = 0.0f;
    stopAllPumps();
  } else if (upper.startsWith("TARGET ")) {
    targetPitchDeg = constrain(line.substring(7).toFloat(), -15.0f, 15.0f);
  } else if (upper.startsWith("PUMP_PITCH ")) {
    // e.g., PUMP_PITCH 25  (transfers +25 mL Aft -> Fwd in manual mode)
    manualTransferPitchRemainingMl = line.substring(11).toFloat();
  } else if (upper.startsWith("SET_VOL ")) {
    // Sync estimated tank volumes after physical syringe adjustment: SET_VOL <fwd> <aft>
    int sp1 = line.indexOf(' ', 8);
    if (sp1 > 0) {
      float fwd = line.substring(8, sp1).toFloat();
      float aft = line.substring(sp1 + 1).toFloat();
      tanks.volFwdMl = constrain(fwd, 0.0f, TANK_CAPACITY_ML);
      tanks.volAftMl = constrain(aft, 0.0f, TANK_CAPACITY_ML);
    }
  } else if (upper.startsWith("TUNE ")) {
    // TUNE <kp> <ki> <kd>
    int s1 = line.indexOf(' ', 5);
    int s2 = (s1 > 0) ? line.indexOf(' ', s1 + 1) : -1;
    if (s1 > 0 && s2 > s1) {
      pitchCtrl.kp = line.substring(5, s1).toFloat();
      pitchCtrl.ki = line.substring(s1 + 1, s2).toFloat();
      pitchCtrl.kd = line.substring(s2 + 1).toFloat();
      rollCtrl.kp = pitchCtrl.kp;
      rollCtrl.ki = pitchCtrl.ki;
      rollCtrl.kd = pitchCtrl.kd;
      pitchCtrl.reset();
      rollCtrl.reset();
    }
  } else if (upper == "RESET_WATCHDOG") {
    watchdogTripped = false;
    pumpActiveStartMs = 0;
  } else if (upper == "HELP") {
    Serial.println(F("Commands: CALIBRATE | MODE PID | MODE BANGBANG | MODE MANUAL | "
                     "TARGET <deg> | PUMP_PITCH <ml> | SET_VOL <fwd> <aft> | "
                     "TUNE <kp> <ki> <kd> | RESET_WATCHDOG"));
  }
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuffer.length() > 0) {
        handleSerialCommand(serialBuffer);
        serialBuffer = "";
      }
    } else if (serialBuffer.length() < 96) {
      serialBuffer += c;
    }
  }
}

// ============================================================================
// TELEMETRY OUTPUT (JSON)
// ============================================================================
void emitTelemetry() {
  Serial.print(F("{\"t_ms\":"));         Serial.print(millis());
  Serial.print(F(",\"imu_ok\":"));       Serial.print(imuConnected ? 1 : 0);
  Serial.print(F(",\"mode\":\""));       Serial.print(modeName(pitchCtrl.mode));
  Serial.print(F("\",\"pitch_deg\":"));  Serial.print(pitchDeg, 2);
  Serial.print(F(",\"roll_deg\":"));     Serial.print(rollDeg, 2);
  Serial.print(F(",\"target_deg\":"));   Serial.print(targetPitchDeg, 2);
  Serial.print(F(",\"vol_fwd\":"));      Serial.print(tanks.volFwdMl, 1);
  Serial.print(F(",\"vol_aft\":"));      Serial.print(tanks.volAftMl, 1);
  Serial.print(F(",\"vol_port\":"));     Serial.print(tanks.volPortMl, 1);
  Serial.print(F(",\"vol_stbd\":"));     Serial.print(tanks.volStbdMl, 1);
  Serial.print(F(",\"cg_cm\":"));        Serial.print(tanks.cgPitchCm(), 2);
  Serial.print(F(",\"mac_pct\":"));      Serial.print(tanks.percentMAC(), 1);
  Serial.print(F(",\"safe_cg\":"));      Serial.print(tanks.isWithinSafeEnvelope() ? 1 : 0);
  Serial.print(F(",\"flow_pitch\":"));   Serial.print(activePitchFlowMlS, 2);
  Serial.print(F(",\"flow_roll\":"));    Serial.print(activeRollFlowMlS, 2);
  Serial.print(F(",\"watchdog\":"));     Serial.print(watchdogTripped ? 1 : 0);
  Serial.println(F("}"));
}

// ============================================================================
// ARDUINO SETUP & MAIN LOOP
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);

#if defined(ESP32)
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
#else
  Wire.begin();
#endif

  pinMode(PIN_PUMP_PITCH_PWM, OUTPUT);
  pinMode(PIN_PUMP_PITCH_IN1, OUTPUT);
  pinMode(PIN_PUMP_PITCH_IN2, OUTPUT);
  pinMode(PIN_PUMP_ROLL_PWM, OUTPUT);
  pinMode(PIN_PUMP_ROLL_IN1, OUTPUT);
  pinMode(PIN_PUMP_ROLL_IN2, OUTPUT);

  pinMode(PIN_MODE_SWITCH, INPUT_PULLUP);
  pinMode(PIN_BTN_FWD, INPUT_PULLUP);
  pinMode(PIN_BTN_AFT, INPUT_PULLUP);
  pinMode(PIN_BTN_CALIBRATE, INPUT_PULLUP);
  pinMode(PIN_STATUS_LED, OUTPUT);

  stopAllPumps();
  tanks.initDefaults();

  imuConnected = initMPU6050();
  if (imuConnected) {
    delay(200);
    calibrateIMU();
  }

  unsigned long now = millis();
  lastImuMs = now;
  lastCtrlMs = now;
  lastTelemetryMs = now;
  lastModeSwitchState = digitalRead(PIN_MODE_SWITCH);
}

void loop() {
  unsigned long now = millis();
  pollSerialCommands();

  // Edge-detected physical Auto/Manual toggle switch (won't fight Serial/Web UI if unconnected)
  int swState = digitalRead(PIN_MODE_SWITCH);
  if (swState != lastModeSwitchState) {
    lastModeSwitchState = swState;
    if (swState == LOW) {
      watchdogTripped = false;
      pitchCtrl.mode = ControlMode::PID_AUTO;
      rollCtrl.mode  = ControlMode::PID_AUTO;
      pitchCtrl.reset();
      rollCtrl.reset();
    } else {
      pitchCtrl.mode = ControlMode::MANUAL;
      rollCtrl.mode  = ControlMode::MANUAL;
      stopAllPumps();
    }
  }

  // Physical calibrate pushbutton
  if (digitalRead(PIN_BTN_CALIBRATE) == LOW) {
    stopAllPumps();
    calibrateIMU();
    delay(300);
  }

  // 1. High-frequency IMU update (100 Hz)
  if (now - lastImuMs >= IMU_PERIOD_MS) {
    float dtImu = (now - lastImuMs) * 0.001f;
    lastImuMs = now;
    updateIMU(dtImu);
  }

  // 2. Control Loop (20 Hz)
  if (now - lastCtrlMs >= CTRL_PERIOD_MS) {
    float dtCtrl = (now - lastCtrlMs) * 0.001f;
    lastCtrlMs = now;

    // Physical toggle switch overrides to MANUAL if pulled HIGH (switch open)
    // Remove or comment out if controlling purely via Serial/Web UI without switch
    bool manualBtnFwd = (digitalRead(PIN_BTN_FWD) == LOW);
    bool manualBtnAft = (digitalRead(PIN_BTN_AFT) == LOW);

    float pitchCmd = 0.0f;
    float rollCmd  = 0.0f;

    if (manualBtnFwd || manualBtnAft) {
      pitchCmd = manualBtnFwd ? 0.85f : -0.85f;
    } else if (fabsf(manualTransferPitchRemainingMl) > 0.5f) {
      pitchCmd = (manualTransferPitchRemainingMl > 0.0f) ? 0.85f : -0.85f;
    } else if (pitchCtrl.mode != ControlMode::MANUAL && imuConnected && !watchdogTripped) {
      // Positive pitchDeg (nose up / aft heavy) -> need fluid Aft -> Fwd (+cmd)
      // Since error = target - pitchDeg, negate if target=0 and pitch>0 -> pump +cmd
      pitchCmd = -pitchCtrl.update(targetPitchDeg, pitchDeg, dtCtrl);
      if (NUM_AXES == 2) {
        rollCmd = -rollCtrl.update(targetRollDeg, rollDeg, dtCtrl);
      }
    }

    // Safety bounds check
    bool allowPitch = tanks.canPumpPitch(pitchCmd) && !watchdogTripped;
    bool allowRoll  = tanks.canPumpRoll(rollCmd) && !watchdogTripped;

    activePitchFlowMlS = driveHBridge(
      PIN_PUMP_PITCH_PWM, PIN_PUMP_PITCH_IN1, PIN_PUMP_PITCH_IN2,
      pitchCmd, INVERT_PITCH_PUMP, allowPitch);

    if (NUM_AXES == 2) {
      activeRollFlowMlS = driveHBridge(
        PIN_PUMP_ROLL_PWM, PIN_PUMP_ROLL_IN1, PIN_PUMP_ROLL_IN2,
        rollCmd, INVERT_ROLL_PUMP, allowRoll);
    }

    // Track continuous pump runtime watchdog
    if (fabsf(activePitchFlowMlS) > 0.05f || fabsf(activeRollFlowMlS) > 0.05f) {
      if (pumpActiveStartMs == 0) pumpActiveStartMs = now;
      if (now - pumpActiveStartMs > MAX_PUMP_CONTINUOUS_MS) {
        watchdogTripped = true;
        stopAllPumps();
      }
    } else {
      pumpActiveStartMs = 0;
    }

    // Integrate transferred fluid into tank volume model
    tanks.integratePitchFlow(activePitchFlowMlS, dtCtrl);
    if (fabsf(manualTransferPitchRemainingMl) > 0.0f) {
      float moved = activePitchFlowMlS * dtCtrl;
      manualTransferPitchRemainingMl -= moved;
      if (fabsf(manualTransferPitchRemainingMl) <= 0.5f) {
        manualTransferPitchRemainingMl = 0.0f;
      }
    }
    tanks.integrateRollFlow(activeRollFlowMlS, dtCtrl);

    digitalWrite(PIN_STATUS_LED,
                 (fabsf(activePitchFlowMlS) > 0.05f) ? HIGH : LOW);
  }

  // 3. Stream telemetry (10 Hz)
  if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = now;
    emitTelemetry();
  }
}
