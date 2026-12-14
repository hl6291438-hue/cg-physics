# Equipment & Bill of Materials (BOM)

All prices below are typical retail prices (USD) from Amazon, AliExpress, SparkFun/Adafruit, or local hardware stores as of 2025–2026. Choosing **Tier 1 (2-Chamber Pitch Model)** keeps the total hardware cost around **$55–$75**.

---

## 1. Core Electronics & Control (~$28–$38)

| Qty | Component | Purpose | Est. Price (USD) | Notes / Where to Buy |
| :---: | :--- | :--- | :---: | :--- |
| 1 | **ESP32 DevKit V1** (or **Arduino Uno/Nano**) | Runs PID control loop, reads IMU, streams telemetry | $7–$12 | ESP32 recommended (faster, built-in Wi-Fi + USB Serial). Arduino Uno/Nano also supported in firmware. |
| 1 | **MPU6050 6-Axis IMU Breakout (GY-521)** | Measures beam pitch & roll angle ($\pm 0.1^\circ$ filtered) | $3–$5 | Uses I2C (`SDA`/`SCL`). Mount rigidly near pivot center. |
| 1 | **L298N Dual H-Bridge Motor Driver** (or **TB6612FNG**) | Drives DC pumps in forward & reverse with PWM speed control | $4–$8 | 1 L298N handles 2 bidirectional pumps (enough for full 4-tank Pitch+Roll, or 1–2 pumps for 2-tank). |
| 1 | **0.96" OLED I2C Display (SSD1306)** *(Optional)* | Displays live tilt angle, tank volumes & Auto/Manual status on model | $4–$6 | Great visual readout on the rig itself even without a laptop. |
| 1 | **12V 2A DC Wall Power Adapter + Barrel Jack** | Powers pumps reliably (never power motors from USB!) | $7–$9 | If using 5V pumps, use a 5V 3A USB power supply instead. |
| 1 | **Breadboard + Male-Female Jumper Wires + Toggle Switch** | Solderless prototyping + emergency pump kill switch | $6–$8 | Include a physical **Auto / Manual** switch or pushbuttons for visitors. |

---

## 2. Fluid Handling & Chambers (~$18–$32)

| Qty | Component | Purpose | Est. Price (USD) | Notes / Alternatives |
| :---: | :--- | :--- | :---: | :--- |
| 1–2 | **12V DC Peristaltic Dosing Pump (e.g., G328 / Kamoer style)** | Transfers fluid bidirectionally at steady flow (~1.5–2.5 mL/s) | $10–$14 each | **Best choice:** Reversible polarity reverses flow direction; holds fluid when off (no back-siphoning!). Order 1 for 2-tank Pitch, 2 for 4-tank Pitch+Roll. |
| *Alt* | *2x Mini 5V Submersible Water Pumps + Check Valves* | *Budget alternative if peristaltic pumps are unavailable* | *$8–$12 pair* | *Faster flow, harder to meter precisely; requires two one-way tubes and check valves to avoid siphoning.* |
| 2–4 | **Clear Rectangular Acrylic / PETG Containers (300–500 mL)** | Transparent Nose/Tail (and Port/Stbd) fluid chambers | $6–$12 set | Dollar-store clear food containers, graduated specimen jars, or clear acrylic boxes. Add mL scale stickers! |
| 2 m | **Soft Silicone Tubing (3mm ID × 5mm OD or match pump)** | Connects chambers through pumps | $4–$6 | Must be soft silicone (not stiff vinyl/PVC) so pivot torque is minimal. |
| 1 | **Coarse Aquarium Filter Sponge** | Cut into inserts inside tanks to dampen fluid slosh | $3–$5 | Critical for clean PID stability! |
| 1 | **Blue/Green Food Coloring + Distilled Water** | High-visibility fluid for judges and camera | $2–$3 | Distilled water prevents mineral buildup in tubing. |

---

## 3. Airframe, Stand & Mechanical Hardware (~$12–$22)

| Qty | Component | Purpose | Est. Price (USD) | Notes / Alternatives |
| :---: | :--- | :--- | :---: | :--- |
| 1 | **Balance Beam (60 cm × 6 cm)** | Represents aircraft fuselage | $5–$10 | Lightweight 1/4" plywood, poplar strip, balsa/basswood laminate, or 2020 aluminum extrusion. |
| 1 | **Support Stand Base (30 cm × 20 cm × 25 cm tall)** | Sturdy A-frame or T-stand holding the pivot above the table | $4–$8 | Scrap plywood, PVC pipe frame, or 3D-printed brackets. |
| 1–2 | **608ZZ Skateboard Ball Bearings + M8 Bolt/Nuts** | Ultra-low-friction pivot axle | $3–$5 | Low friction is essential so small fluid shifts create measurable tilt. |
| 1 | **Set of Calibration Weights (or 50g / 100g brass/steel washers)** | Used by judges/visitors to test disturbance recovery | $0–$5 | Coins or taped metal washers with known mass (e.g., 20 g, 50 g, 100 g) work great! |

---

## 4. Optional Upgrades (If Budget Allows)

- **2× HX711 + 1 kg Load Cells (~$8):** Direct mass measurement under each tank instead of flow-rate integration (eliminates cumulative volume drift over long demos).
- **2× Tactile Pushbuttons + 10kΩ Potentiometer (~$3):** Allows physical manual fluid transfer at the science fair table without needing keyboard input.
- **Acrylic Airplane Silhouette Cutout (~$5):** Mount a painted foamboard/cardboard airplane side-profile behind the beam so visitors immediately recognize the Nose, Tail, Wings, and CG marker!

---

## 5. Total Estimated Budget Summary

| Configuration | Electronics | Fluid System | Structure | **Total** |
| :--- | :---: | :---: | :---: | :---: |
| **Budget 1-Axis (2 Tanks, 1 Peristaltic Pump, Arduino/ESP32)** | ~$25 | ~$20 | ~$12 | **~$57** |
| **Standard 1-Axis (with OLED, switches, nicer acrylic tanks)** | ~$32 | ~$24 | ~$16 | **~$72** |
| **Full 2-Axis (4 Tanks, 2 Peristaltic Pumps, Gimbal)** | ~$35 | ~$40 | ~$22 | **~$97** |

## 6. Tools Needed (Usually Borrowed / At Home / School Lab)
- Hot glue gun or silicone sealant (for securing tank fittings and waterproofing)
- Drill + drill bits (for tank tube holes and pivot bolt)
- Phillips screwdriver, wire strippers, ruler, kitchen digital scale (1 g resolution, for calibrating fluid mass & mL markings)
- Laptop with Arduino IDE (free) & Chrome/Edge browser for the interactive display
