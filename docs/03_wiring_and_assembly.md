# Wiring, Mechanical Assembly & Calibration Guide

## 1. System Architecture Diagram

```mermaid
flowchart LR
    PSU["12V 2A DC Supply"] -->|12V + GND| L298N["L298N Motor Driver"]
    L298N -->|5V Out or USB| MCU["ESP32 / Arduino"]
    MPU["MPU6050 IMU (I2C)"] -->|SDA / SCL| MCU
    OLED["0.96 OLED (Optional I2C)"] -->|SDA / SCL| MCU
    BTNS["Mode Switch + Manual Buttons"] -->|Digital Inputs| MCU
    MCU -->|PWM + Direction| L298N
    L298N -->|Channel A| P1["Pitch Peristaltic Pump"]
    L298N -->|Channel B Optional| P2["Roll Peristaltic Pump"]
    P1 <-->|Silicone Tubing| T1["Forward & Aft Chambers"]
    P2 <-->|Silicone Tubing| T2["Port & Stbd Chambers"]
```

---

## 2. Pinout Table (Matches `firmware/cg_balancer/config.h`)

### Option A: ESP32 DevKit V1 (Recommended)

| Signal | ESP32 GPIO | Connected To | Notes |
| :--- | :---: | :--- | :--- |
| **I2C SDA** | `GPIO 21` | MPU6050 `SDA` (+ OLED `SDA`) | 3.3V logic |
| **I2C SCL** | `GPIO 22` | MPU6050 `SCL` (+ OLED `SCL`) | 3.3V logic |
| **Pitch PWM (`ENA`)** | `GPIO 25` | L298N `ENA` | Remove jumper on `ENA` |
| **Pitch Dir 1 (`IN1`)** | `GPIO 26` | L298N `IN1` | Forward/Aft H-bridge |
| **Pitch Dir 2 (`IN2`)** | `GPIO 27` | L298N `IN2` | Forward/Aft H-bridge |
| **Roll PWM (`ENB`)** | `GPIO 14` | L298N `ENB` | Used only in 4-Tank mode |
| **Roll Dir 1 (`IN3`)** | `GPIO 32` | L298N `IN3` | Used only in 4-Tank mode |
| **Roll Dir 2 (`IN4`)** | `GPIO 33` | L298N `IN4` | Used only in 4-Tank mode |
| **Auto/Manual Switch** | `GPIO 4` | Toggle switch to `GND` | `INPUT_PULLUP` (LOW = Auto) |
| **Manual Pump Fwd** | `GPIO 18` | Pushbutton to `GND` | Pumps Aft $\rightarrow$ Fwd |
| **Manual Pump Aft** | `GPIO 19` | Pushbutton to `GND` | Pumps Fwd $\rightarrow$ Aft |
| **Zero/Calibrate** | `GPIO 23` | Pushbutton to `GND` | Zeroes IMU level reference |
| **Status LED** | `GPIO 2` | Built-in LED | Blinks when balancing |

### Option B: Arduino Uno / Nano

| Signal | Arduino Pin | Connected To |
| :--- | :---: | :--- |
| **I2C SDA / SCL** | `A4` / `A5` | MPU6050 + OLED |
| **Pitch `ENA / IN1 / IN2`** | `D5` / `D6` / `D7` | L298N Channel A |
| **Roll `ENB / IN3 / IN4`** | `D9` / `D8` / `D10` | L298N Channel B |
| **Auto/Manual Switch** | `D2` | Toggle switch to `GND` |
| **Manual Fwd / Aft** | `D3` / `D4` | Pushbuttons to `GND` |
| **Zero/Calibrate** | `D11` | Pushbutton to `GND` |

> **CRITICAL POWER RULE:** Always connect the **GND** of the 12V battery/adapter, the L298N `GND`, and the ESP32/Arduino `GND` together (common ground). Never draw pump motor current through the microcontroller's 5V/3.3V regulator pin.

---

## 3. Mechanical Build Instructions

### Step 1: Build the Support Stand & Pivot
1. Cut a stable plywood base (`30 cm × 20 cm`) and two vertical uprights (`22–25 cm` tall) spaced `8 cm` apart.
2. Press two **608ZZ ball bearings** into holes near the top of the uprights and pass an `M8` bolt through them as the horizontal pitch axle.
3. Attach the `60 cm` balance beam to the axle using a small bracket so the **beam hangs 1–2 cm below the axle centerline**.
   - *Why?* Placing the structural CG slightly below the pivot creates a gentle gravitational restoring torque ($k_\theta \approx m g d_{\text{offset}}$). Without this offset, the beam behaves like an unstable inverted pendulum or flips hard against the end stops on tiny imbalances!
4. Add soft foam **mechanical angle stops** on the stand so the beam tilts safely between **$-18^\circ$ and $+18^\circ$** without crashing onto the table.

### Step 2: Prepare & Mount the Fluid Chambers
1. Mount **Forward Tank** at $x = -22\text{ cm}$ (Nose) and **Aft Tank** at $x = +22\text{ cm}$ (Tail) symmetrically from the pivot ($x = 0$).
2. Drill two small holes in the top lid of each container:
   - One snug hole for the silicone fluid tube reaching the **bottom corner** of the tank.
   - One tiny **1–2 mm air vent hole** so air pressure equalizes when fluid enters or leaves (otherwise vacuum lock stops pumping!).
3. Place a strip of **coarse open-cell aquarium sponge** inside each tank to prevent sloshing waves while allowing water to flow freely.
4. Stick a printed millimeter/milliliter scale (`0 mL` to `300 mL`) onto the front face of each container.

### Step 3: Mount IMU & Tubing
1. Fasten the **MPU6050** rigidly at the center of the beam directly over the pivot, keeping its `X` or `Y` axis aligned with the beam's pitch axis.
2. Mount the peristaltic pump(s) near the center of the beam (or on the stationary base with loose vertical U-loops of soft silicone tubing reaching the tanks). Mounting the pump on the stationary base reduces moving mass, while the loose vertical U-loop through the pivot axis minimizes tubing spring force.
3. Fill both tanks equally (e.g., `150 mL` each of blue-dyed distilled water) and prime the tubing so no large air bubbles remain.

---

## 4. Calibration Procedure (Do Before Running Experiments)

1. **Zero-Balance Trim:** With `150 mL` in each tank and pumps OFF, place small trim washers/clay on the lighter side until the beam rests visibly level (verify with a bubble level or smartphone inclinometer).
2. **IMU Zero Calibration:** Hold or rest the beam level, open Serial Monitor at `115200` baud, and send `CALIBRATE` (or press the Zero button). Firmware averages 200 samples to save `pitchOffsetDeg`.
3. **Pump Flow-Rate Calibration (`PUMP_FLOW_ML_PER_SEC`):**
   - Put `200 mL` in the Forward tank and `50 mL` in the Aft tank.
   - Run the pump at 100% PWM for exactly `20 seconds` (`TEST_PUMP 20` or manual button + stopwatch).
   - Measure transferred volume $\Delta V$ using a kitchen scale ($1\text{ g} \approx 1\text{ mL}$ for water).
   - Compute `flowRate = ΔV / 20.0` (typically `1.5` to `2.5 mL/s`) and update `PUMP_MAX_FLOW_ML_S` in `config.h`.
4. **PID Tuning Starting Point:**
   - Start with `KP = 18.0`, `KI = 1.5`, `KD = 6.0`, `DEADBAND_DEG = 0.6`.
   - If the beam oscillates continuously back and forth $\rightarrow$ reduce `KP` or increase `KD` / `DEADBAND_DEG`.
   - If the beam stops slightly tilted (e.g., $1.5^\circ$ off level) $\rightarrow$ gently increase `KI` or lower `DEADBAND_DEG`.

---

## 5. Electrical & Water Safety Checklist
- [ ] All wiring and electronics are mounted **above** or **isolated from** fluid chambers in a splash-guarded box or on the stationary stand.
- [ ] Drip tray / paper towels placed beneath tubing joints during initial priming.
- [ ] 12V power adapter unplugged whenever modifying wires.
- [ ] Silicone tube ends pushed completely onto pump barbs and secured with small zip ties.
- [ ] Physical toggle switch tested to immediately halt pumps in Manual/Stop mode.
