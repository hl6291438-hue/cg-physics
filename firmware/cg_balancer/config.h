#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================================
// 1. HARDWARE CONFIGURATION
// ============================================================================
// Set to 1 for 2-tank Pitch only (Forward <-> Aft)
// Set to 2 for 4-tank Pitch + Roll (Fwd/Aft + Port/Starboard)
#define NUM_AXES 1

// Serial baud rate (must match Web Simulator / Serial Monitor)
#define SERIAL_BAUD 115200

// Invert sensor or pump signs if wired/mounted backwards
#define INVERT_PITCH_SENSOR 0
#define INVERT_ROLL_SENSOR  0
#define INVERT_PITCH_PUMP   0
#define INVERT_ROLL_PUMP    0

// ============================================================================
// 2. PIN MAPPING (ESP32 vs Arduino Uno/Nano)
// ============================================================================
#if defined(ESP32)
  #define PIN_I2C_SDA       21
  #define PIN_I2C_SCL       22

  // L298N Channel A: Pitch Pump (+ moves Aft -> Fwd, - moves Fwd -> Aft)
  #define PIN_PUMP_PITCH_PWM 25
  #define PIN_PUMP_PITCH_IN1 26
  #define PIN_PUMP_PITCH_IN2 27

  // L298N Channel B: Roll Pump (+ moves Stbd -> Port, - moves Port -> Stbd)
  #define PIN_PUMP_ROLL_PWM  14
  #define PIN_PUMP_ROLL_IN1  32
  #define PIN_PUMP_ROLL_IN2  33

  #define PIN_MODE_SWITCH    4    // LOW = Auto, HIGH = Manual
  #define PIN_BTN_FWD        18   // LOW = Manual pump Aft -> Fwd
  #define PIN_BTN_AFT        19   // LOW = Manual pump Fwd -> Aft
  #define PIN_BTN_CALIBRATE  23   // LOW = Zero IMU pitch/roll reference
  #define PIN_STATUS_LED     2
#else
  // Arduino Uno / Nano (ATmega328P)
  #define PIN_PUMP_PITCH_PWM 5
  #define PIN_PUMP_PITCH_IN1 6
  #define PIN_PUMP_PITCH_IN2 7

  #define PIN_PUMP_ROLL_PWM  9
  #define PIN_PUMP_ROLL_IN1  8
  #define PIN_PUMP_ROLL_IN2  10

  #define PIN_MODE_SWITCH    2
  #define PIN_BTN_FWD        3
  #define PIN_BTN_AFT        4
  #define PIN_BTN_CALIBRATE  11
  #define PIN_STATUS_LED     13
#endif

// ============================================================================
// 3. TANK GEOMETRY & PUMP CALIBRATION
// ============================================================================
constexpr float ARM_PITCH_CM        = 22.0f;   // Distance from pivot to Fwd/Aft tanks
constexpr float ARM_ROLL_CM         = 16.0f;   // Distance from pivot to Port/Stbd tanks
constexpr float BEAM_DRY_MASS_G     = 420.0f;  // Dry mass of beam + hardware (g)
constexpr float CHORD_LENGTH_CM     = 14.0f;   // Reference MAC chord for %MAC readout
constexpr float MAC_LE_OFFSET_CM    = -4.2f;   // Leading edge station relative to pivot
constexpr float SAFE_MAC_MIN_PCT    = 18.0f;   // Forward safe CG envelope (% MAC)
constexpr float SAFE_MAC_MAX_PCT    = 36.0f;   // Aft safe CG envelope (% MAC)

constexpr float TANK_CAPACITY_ML    = 300.0f;  // Physical tank capacity
constexpr float TANK_MIN_SAFE_ML    = 20.0f;   // Prevent pump dry-run
constexpr float TANK_MAX_SAFE_ML    = 280.0f;  // Prevent overflow
constexpr float INITIAL_TANK_VOL_ML = 150.0f;  // Starting volume per chamber

// Calibrated peristaltic pump flow rate at 100% PWM (mL/s)
constexpr float PUMP_MAX_FLOW_ML_S  = 2.4f;
// Minimum PWM duty (0..255) needed for motor to overcome static friction
constexpr int   PUMP_MIN_PWM        = 85;
// Watchdog limit for continuous single-direction pumping (ms)
constexpr unsigned long MAX_PUMP_CONTINUOUS_MS = 20000UL;

// ============================================================================
// 4. CONTROL LOOP & PID DEFAULTS
// ============================================================================
constexpr unsigned long IMU_PERIOD_MS       = 10;   // 100 Hz IMU fusion
constexpr unsigned long CTRL_PERIOD_MS      = 50;   // 20 Hz PID update
constexpr unsigned long TELEMETRY_PERIOD_MS = 100;  // 10 Hz JSON stream

constexpr float DEFAULT_KP          = 0.16f;  // Normalized output [-1..1] per deg
constexpr float DEFAULT_KI          = 0.015f;
constexpr float DEFAULT_KD          = 0.045f;
constexpr float DEFAULT_DEADBAND_DEG = 0.6f;  // Ignore tiny noise around level
constexpr float INTEGRAL_MAX_LIMIT  = 0.45f;  // Anti-windup clamp
constexpr float COMPLEMENTARY_ALPHA = 0.96f;  // Gyro weight in complementary filter

#endif
