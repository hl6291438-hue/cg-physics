# Project Plan: Automated Aircraft Center of Gravity (CG) Balancing System

## 1. Engineering Vision & Real-World Inspiration
In aviation, an aircraft's **Center of Gravity (CG)** must stay within a strict aerodynamic envelope relative to the wing's **Mean Aerodynamic Chord (MAC)**.
- **Too far forward (Nose-Heavy):** Requires excessive downward tail force to keep the nose up, increasing induced drag, fuel burn, and takeoff/landing speeds.
- **Too far aft (Tail-Heavy):** Reduces longitudinal pitch stability, making the aircraft difficult or impossible to recover from a stall.

Real aircraft solve this dynamically with **Fuel Trim Systems**:
- **Concorde:** Pumped jet fuel rearward to a trim tank during supersonic acceleration (to counter the rearward shift of the center of lift at Mach 2) and pumped it forward during deceleration.
- **Airbus A380 & A330 / Boeing 747-400:** Use an aft **Trim Tank** in the horizontal stabilizer to maintain optimal CG during cruise, saving up to 1–3% fuel by minimizing horizontal tail trim drag.

**Our Science Fair Model:**
We build a benchtop pivoting balance beam (representing the fuselage, with an optional cross-axis for roll) carrying clear fluid chambers connected by peristaltic/micro water pumps. An **MPU6050 Inertial Measurement Unit (IMU)** measures the tilt angle in real time, and a microcontroller runs a **PID (Proportional–Integral–Derivative) control loop** to pump dyed water between tanks until the CG returns to the balanced datum ($\theta \approx 0^\circ$).

To make the project highly engaging for judges and visitors, the hardware pairs with an **Interactive Web Display** (`simulator/index.html`) where anyone can manually add/remove fluid in individual chambers or place a test weight on the beam and watch the automated CG system rebalance in real time.

---

## 2. Two Build Tiers (Choose Based on Time & Budget)

| Feature | **Tier 1: 1-Axis Pitch Model (Recommended Starter)** | **Tier 2: 2-Axis Pitch + Roll Model (Advanced)** |
| :--- | :--- | :--- |
| **Axes Controlled** | Pitch (Forward $\leftrightarrow$ Aft) | Pitch (Fwd/Aft) + Roll (Port/Starboard) |
| **Chambers** | 2 clear tanks (Nose & Tail) | 4 clear tanks (Fwd, Aft, Port, Stbd) |
| **Pumps** | 1 reversible peristaltic pump (or 2 one-way pumps) | 2 reversible pumps (or 4 one-way pumps) |
| **Pivot Mechanism** | Single ball-bearing axle on A-frame stand | Universal joint (U-joint) or 2-axis gimbal |
| **Estimated Cost** | **~$55–$70** | **~$80–$105** |
| **Build Time** | 1–2 weekends | 2–3 weekends |

> **Recommendation:** Build **Tier 1 (2-Tank Pitch)** first! Our firmware and web simulator support **both** 2-tank and 4-tank configurations via a single mode setting (`NUM_AXES = 1` or `2`). Getting 1-axis working reliably with clean experimental data beats a leaky 2-axis build every time.

---

## 3. Six-Week Science Fair Schedule

| Week | Phase | Key Deliverables |
| :--- | :--- | :--- |
| **Week 1** | **Research & Design** | Study aircraft CG/MAC theory, finalize 1-axis vs 2-axis design, order parts from BOM, test the interactive software simulator (`simulator/index.html`). |
| **Week 2** | **Mechanical Fabrication** | Build base stand and low-friction pivot beam; mount transparent acrylic/PETG tanks with ruler volume markings (mL); add anti-slosh sponge/baffle inserts; leak-test with dyed water. |
| **Week 3** | **Electronics & Plumbing** | Wire microcontroller, MPU6050 IMU, L298N motor driver(s), and pumps on a breadboard/perfboard; route silicone tubing with slack loops at the pivot so tubing stiffness doesn't bias balance. |
| **Week 4** | **Firmware & Calibration** | Upload `cg_balancer.ino`; measure pump flow rate ($\text{mL/s}$); zero the IMU; tune PID gains ($K_p, K_i, K_d$) and deadband so the beam settles cleanly without sloshing oscillation. |
| **Week 5** | **Formal Experiments** | Run 3+ controlled trials per condition: (A) Open-Loop (Control), (B) Bang-Bang threshold control, (C) PID closed-loop control across small, medium, and large fluid/weight disturbances. Record settling time, overshoot, and residual tilt. |
| **Week 6** | **Report, Board & Demo Polish** | Complete `04_formal_science_fair_report.md` with real measured graphs; print tri-fold board; test live interactive demo (physical beam + laptop dashboard) for 2-minute judge pitch. |

---

## 4. Engineering Design Considerations (Judges Love These!)

1. **Anti-Slosh Baffles:** Moving water sloshes back and forth, creating phase lag that destabilizes a simple controller. Inserting coarse open-cell aquarium sponge or perforated plastic dividers inside each tank dampens slosh while letting water flow freely.
2. **Restoring Torque vs. Neutral Equilibrium:** If the beam's vertical CG is *exactly* at the pivot axle, *any* tiny imbalance flips it all the way to the mechanical stops. Placing the pivot **slightly above** the beam's structural CG (by ~1–2 cm, like a high-wing aircraft or shallow pendulum) gives a gentle restoring torque so $\theta$ varies smoothly with CG offset ($x_{\text{CG}}$).
3. **Flexible Tubing Routing:** Stiff tubing crossing the pivot acts like a spring. Route soft, thin-wall silicone tubing vertically down through/beside the pivot axis in a loose U-loop so it exerts near-zero torque.
4. **Dry-Run & Overflow Safety:** Software tracks estimated fluid volume in each chamber (via calibrated flow rate $\times$ pump duty $\times$ time) and enforces `MIN_VOL_ML` and `MAX_VOL_ML` bounds plus a 15-second continuous-run watchdog cutoff.
