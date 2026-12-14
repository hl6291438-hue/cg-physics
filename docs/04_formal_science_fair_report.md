# Formal Science Fair Report Template & Technical Reference

> **How to use this document:** Sections with `[FILL IN WITH YOUR MEASURED DATA]` mark where you insert your own physical measurements after building and testing the model. All physics derivations, background research, experimental design, and baseline simulated benchmark tables are complete and ready to reference.

---

# Title: Automated Fluid-Transfer Center of Gravity (CG) Balancing System Inspired by Aircraft Fuel Trim Control

**Student Name:** `[Your Name]`  
**Grade / Division:** `[Grade & Category — e.g., Engineering Mechanics / Embedded Systems]`  
**School:** `[School Name]`  
**Date:** `[Date]`

---

## 1. Abstract

In aerospace engineering, maintaining an aircraft's Center of Gravity (CG) within a safe longitudinal envelope is essential for flight stability, maneuverability, and fuel efficiency. Commercial and supersonic aircraft such as the Airbus A380 and the Concorde actively pump fuel between forward and aft trim tanks to adjust CG during flight. This engineering project designs, builds, and evaluates a benchtop scale model of an automated fluid-transfer CG balancing system.

The prototype consists of a pivoting aluminum/wood balance beam representing an aircraft fuselage carrying transparent fluid chambers connected by a bidirectional peristaltic pump. An MPU6050 Inertial Measurement Unit (IMU) measures beam pitch angle in real time, and an embedded microcontroller executes a closed-loop Proportional–Integral–Derivative (PID) control algorithm to transfer dyed water between chambers until equilibrium ($\theta = 0^\circ \pm 0.6^\circ$) is restored. The physical system is paired with a real-time interactive software simulator allowing observers to perturb fluid volumes or add external payloads and observe the controller response.

Experimental testing compares three control strategies—(1) Uncontrolled Open-Loop, (2) Bang-Bang Threshold Control, and (3) Closed-Loop PID Control—under standardized fluid imbalances and external payload disturbances. *[Insert your final measured summary here, e.g.: Closed-loop PID control reduced steady-state pitch error from $X^\circ$ to $<0.5^\circ$ within $Y\text{ s}$ while eliminating the continuous limit-cycle oscillation observed in Bang-Bang control.]*

---

## 2. Background Research

### 2.1 Aircraft Center of Gravity and Mean Aerodynamic Chord (MAC)
Every rigid body behaves as though its total weight acts at a single point called the **Center of Gravity (CG)**. In aviation, CG location is commonly expressed as a percentage of the wing's **Mean Aerodynamic Chord (% MAC)**.
- **Forward CG Limit:** If the CG moves too far forward, the aircraft becomes overly stable (nose-heavy). The horizontal stabilizer must generate large downward aerodynamic lift to keep the nose level, creating excess **trim drag**, increasing fuel burn, and raising stall speed.
- **Aft CG Limit:** If the CG moves too far rearward, static longitudinal stability decreases, pitch control becomes overly sensitive, and recovery from an aerodynamic stall becomes hazardous.

### 2.2 Real-World Fuel Trim Systems
1. **Concorde (1969–2003):** As Concorde accelerated past Mach 1 to Mach 2.04, the wing's Center of Pressure shifted rearward. Rather than deflecting elevons downward (which causes high supersonic drag), engineers installed an active fuel-transfer system that pumped fuel from forward tanks into an aft trim tank during acceleration, and pumped it forward before subsonic descent.
2. **Airbus A380 / A330 & Boeing 747-400:** Long-haul airliners include a tail **Trim Tank** inside the horizontal stabilizer. Automatically shifting CG aft toward the optimal cruise target reduces horizontal-tail trim drag by roughly 1–3%, saving thousands of kilograms of fuel on transoceanic flights.

### 2.3 Control Theory: Open-Loop vs. Bang-Bang vs. PID
- **Open-Loop:** No sensor feedback; disturbances remain uncorrected.
- **Bang-Bang (On/Off) Control:** Runs the pump at full speed whenever $|\theta| > \theta_{\text{thresh}}$. Simple, but momentum and fluid transit lag cause overshoot and continuous hunting oscillation around zero.
- **PID Control:** Modulates pump speed continuously based on current error ($P$), accumulated steady-state offset ($I$), and rate of tilt change ($D$):
  $$u(t) = K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}$$
  Combined with a small deadband and integral anti-windup, PID delivers fast response with minimal overshoot.

---

## 3. Engineering Goal, Hypothesis & Variables

### Engineering Goal
Design and construct a low-cost, automated fluid-transfer balancing system capable of detecting asymmetric weight or fluid distributions and pumping fluid between chambers to restore level balance ($\theta \to 0^\circ$) smoothly and safely.

### Hypothesis
If a closed-loop **PID controller** modulates bidirectional peristaltic pump speed using real-time IMU tilt feedback, then the balance beam will recover from fluid or payload disturbances to within $\pm 1.0^\circ$ of level **faster and with less oscillation** than a simple Bang-Bang (On/Off) controller, while tracking and maintaining fluid volumes within safe tank limits.

### Variables
- **Independent Variable:** Control algorithm (None / Open-Loop vs. Bang-Bang vs. PID) and initial disturbance magnitude (e.g., `50 mL`, `100 mL`, `150 mL` fluid imbalance or `50 g` payload shift).
- **Dependent Variables:**
  1. **Settling Time ($t_s$):** Time (seconds) for beam angle to enter and stay within $\pm 1.0^\circ$ of horizontal.
  2. **Steady-State Error ($|\theta_{\text{ss}}|$):** Residual tilt angle (degrees) after settling.
  3. **Peak Overshoot (%):** Maximum angle past $0^\circ$ during recovery.
  4. **Fluid Transferred (mL):** Net volume pumped to re-center CG.
- **Controlled Variables:** Total initial fluid volume (`300 mL`), pivot geometry and vertical offset, tubing length/routing, supply voltage (`12.0 V`), anti-slosh sponge inserts, and ambient flat table surface.

---

## 4. Physics & Mathematical Model

Consider a rigid balance beam of structural mass $M_b$ pivoted at $(0, 0)$ with its structural CG located at distance $d_b$ directly below the pivot when $\theta = 0$. Two chambers are centered at horizontal stations $x_1 = -L$ (Forward) and $x_2 = +L$ (Aft), holding fluid masses $m_1(t)$ and $m_2(t)$ at height $y_f$ relative to the pivot.

1. **Horizontal CG Relative to Pivot:**
   $$x_{\text{CG}}(t) = \frac{m_2(t)L - m_1(t)L + \sum m_{\text{ext},k} x_k}{M_b + m_1(t) + m_2(t) + \sum m_{\text{ext},k}}$$

2. **Net Gravitational Torque ($\tau_g$):**
   Using positive $\theta$ as Nose-Up / Aft-Heavy (clockwise when nose is left, aft is right):
   $$\tau_g(\theta) = \big[(m_2 - m_1)L + \tau_{\text{ext}}\big] g \cos\theta - \big(M_b d_b + (m_1 + m_2) d_f\big) g \sin\theta$$
   At equilibrium ($\tau_g = 0$):
   $$\tan\theta_{\text{eq}} = \frac{(m_2 - m_1)L + \tau_{\text{ext}}}{M_b d_b + (m_1 + m_2) d_f}$$
   *(This equation explains why a small downward CG offset $d_b > 0$ gives a smooth, measurable tilt angle proportional to fluid imbalance!)*

3. **Rotational Equation of Motion:**
   $$I(t) \ddot{\theta} = \tau_g(\theta) - b \dot{\theta}$$
   where $I(t) = I_{\text{beam}} + (m_1(t) + m_2(t))(L^2 + d_f^2)$ is the total moment of inertia and $b$ is pivot + slosh damping.

4. **Fluid Conservation & Pump Transfer:**
   $$\frac{dm_1}{dt} = -\rho Q(u), \qquad \frac{dm_2}{dt} = +\rho Q(u)$$
   where $\rho \approx 1.0\text{ g/mL}$ for water and $Q(u)$ is the volumetric flow rate ($\text{mL/s}$) commanded by the PID output $u \in [-1, +1]$.

---

## 5. Materials & Equipment
*(See [02_bill_of_materials.md](02_bill_of_materials.md) for the complete itemized BOM and ~$57–$97 pricing table.)*

---

## 6. Experimental Procedure

### Part A: Baseline & Calibration
1. Assemble the stand, balance beam, chambers, MPU6050, L298N, and peristaltic pump per [03_wiring_and_assembly.md](03_wiring_and_assembly.md).
2. Fill Forward and Aft tanks with `150 mL` each of dyed water (`300 mL` total). Verify level equilibrium ($\theta \approx 0^\circ$) and run `CALIBRATE`.
3. Measure actual pump flow rate ($\text{mL/s}$) across 3 timed 20-second runs using a digital gram scale.

### Part B: Disturbance Recovery Trials (3 Trials per Condition)
1. **Condition 1 — Open-Loop (Control):** Set system to `MANUAL/OFF`. Syringe-transfer `75 mL` from Aft to Forward (creating a `150 mL` difference: `225 mL` Fwd, `75 mL` Aft). Record angle over `60 s`.
2. **Condition 2 — Bang-Bang Control:** Enable Bang-Bang mode (`KP = high`, `KI = 0`, `KD = 0`, fixed full speed outside deadband). Introduce the same `75 mL` shift (`225 mL` / `75 mL`). Record time-series angle from Serial/Web Display for `60 s`.
3. **Condition 3 — PID Closed-Loop Control:** Enable `AUTO PID` mode. Introduce the same `75 mL` shift. Record time-series angle, pump duty, settling time ($t_s$), peak overshoot, and final chamber volumes.
4. **Condition 4 — External Payload Shift:** Starting balanced (`150 mL` / `150 mL`), place a `50 g` calibration weight at $x = -20\text{ cm}$ (nose cargo shift). Verify the system pumps water **aft** to counter the solid payload and restore $\theta = 0^\circ$!

---

## 7. Data Tables & Simulated Benchmark Reference

### Table 1: Pump Flow Rate Calibration Log (Fill in with Hardware Data)
| Trial | Pump PWM (%) | Duration (s) | Mass Transferred (g) | Calculated Flow Rate (mL/s) |
| :---: | :---: | :---: | :---: | :---: |
| 1 | 100% | 20.0 | `[ ___ ]` | `[ ___ ]` |
| 2 | 100% | 20.0 | `[ ___ ]` | `[ ___ ]` |
| 3 | 100% | 20.0 | `[ ___ ]` | `[ ___ ]` |
| **Mean** | **100%** | **20.0** | **`[ ___ ]`** | **`[ ___ ]`** |

### Table 2: Physical Trial Results Log (Fill in with Hardware Data)
*(Test Scenario: 75 mL fluid shift $\to$ 225 mL Fwd / 75 mL Aft)*

| Control Mode | Trial | Initial Tilt ($\circ$) | Settling Time $t_s$ (s) | Max Overshoot ($\circ$) | Steady-State Error ($|\theta_{\text{ss}}|^\circ$) | Final Vol Fwd / Aft (mL) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Open-Loop (Off)** | 1–3 Avg | `[ ___ ]` | N/A (Never settles) | N/A | `[ ___ ]` | 225 / 75 |
| **Bang-Bang** | 1–3 Avg | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` / `[ ___ ]` |
| **Closed-Loop PID** | 1 | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` / `[ ___ ]` |
| **Closed-Loop PID** | 2 | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` / `[ ___ ]` |
| **Closed-Loop PID** | 3 | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` | `[ ___ ]` / `[ ___ ]` |

### Table 3: Python Physics Simulation Reference (Generated by `simulation_python/pid_experiments.py`)
Baseline simulated performance (`L = 0.22 m`, `Q_max = 2.5 mL/s`, `dt = 0.02 s`, exported to `simulation_python/experiment_results.csv`):

| Scenario | Mode | Init Tilt ($\circ$) | Settling Time $t_s$ (s) | Overshoot ($\circ$) | Steady Err ($\circ$) | Final Fwd / Aft (mL) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| Nose-Heavy (225/75 mL) | MANUAL | -18.00 | N/A | 0.00 | 18.00 | 225.0 / 75.0 |
| Nose-Heavy (225/75 mL) | BANGBANG | -18.00 | N/A | 5.12 | 3.16 | 151.5 / 148.5 |
| Nose-Heavy (225/75 mL) | PID | -18.00 | 30.8 | 0.05 | 0.18 | 150.1 / 149.9 |
| Tail-Heavy (75/225 mL) | MANUAL | +18.00 | N/A | 0.00 | 18.00 | 75.0 / 225.0 |
| Tail-Heavy (75/225 mL) | BANGBANG | +18.00 | N/A | 5.12 | 3.16 | 148.5 / 151.5 |
| Tail-Heavy (75/225 mL) | PID | +18.00 | 30.8 | 0.05 | 0.18 | 149.9 / 150.1 |
| Cargo Shift (75g @ -20cm) | MANUAL | -18.00 | N/A | 0.00 | 18.00 | 150.0 / 150.0 |
| Cargo Shift (75g @ -20cm) | BANGBANG | -18.00 | N/A | 5.21 | 3.25 | 114.6 / 185.4 |
| Cargo Shift (75g @ -20cm) | PID | -18.00 | 14.5 | 0.18 | 0.10 | 116.0 / 184.0 |

---

## 8. Error Analysis & Limitations

Common sources of experimental error to discuss with judges:
1. **Tubing Stiffness & Meniscus Lag:** Even soft silicone tubing exerts slight spring torque across the pivot, and air bubbles compress slightly before fluid enters the target tank (introducing ~0.5–1.5 s transport delay).
2. **Volume Estimation Drift:** Estimating tank volumes by integrating pump runtime (`flowRate × time`) accumulates small errors over many cycles due to tubing wear or supply voltage droop. Adding **HX711 load cells** or ultrasonic level sensors eliminates this drift.
3. **Fluid Sloshing Dynamics:** Unbaffled water oscillates out of phase with beam tilt; anti-slosh sponge baffles substantially suppress this mode.
4. **Bearing Static Friction (Stiction):** Small imbalances near $0^\circ$ may not overcome bearing friction until error builds up, explaining why a deadband (`0.5°–0.8°`) prevents constant micro-pumping.

---

## 9. Conclusion & Future Improvements

*(Customize after hardware testing)*:
- Summarize whether your hypothesis was supported by comparing $t_s$, overshoot, and $|\theta_{\text{ss}}|$ between Bang-Bang and PID.
- **Future Engineering Upgrades:**
  1. Expand from 1-axis pitch (2 tanks) to 2-axis pitch+roll (4 tanks on a gimbal) using the built-in 4-tank firmware mode.
  2. Add HX711 load cells directly beneath each chamber for closed-loop mass sensing alongside IMU tilt sensing.
  3. Implement **Gain Scheduling** (like real aircraft flight computers) that adapts PID gains dynamically when fluid mass changes.

---

## 10. Tri-Fold Display Board Layout Plan

```text
+---------------------+-------------------------------+---------------------+
|      LEFT PANEL     |         CENTER PANEL          |     RIGHT PANEL     |
|                     |                               |                     |
| 1. Aviation Problem |  TITLE: AUTOMATED CG SYSTEM   | 6. Results & Graphs |
|    - MAC & CG Limits|                               |    - Open-Loop vs   |
|    - Concorde/A380  |  [Large System Photo/Diagram] |      Bang-Bang vs   |
|                     |                               |      PID Angle Plot |
| 2. Hypothesis &     |  4. Engineering Design        |    - Data Tables    |
|    Variables        |     - Schematic + PID Formula |                     |
|                     |     - Anti-Slosh & Pivot Math | 7. Error Analysis   |
| 3. Materials &      |                               |                     |
|    Budget (~$65)    |  5. Procedure Summary         | 8. Conclusion &     |
|                     |                               |    Future Aircraft  |
+---------------------+-------------------------------+---------------------+
         [TABLE IN FRONT: Physical Balance Rig + Laptop Live Display]
```

---

## 11. References
1. Federal Aviation Administration (FAA). *Weight and Balance Handbook (FAA-H-8083-1B)*. U.S. Department of Transportation.
2. NASA Glenn Research Center. *Center of Gravity & Aircraft Stability* — Beginner's Guide to Aeronautics.
3. Rech, J., & Leyman, C. S. *A Case Study by Aerospatiale and British Aerospace on the Concorde*. AIAA Professional Study Series.
4. Åström, K. J., & Murray, R. M. *Feedback Systems: An Introduction for Scientists and Engineers*. Princeton University Press.
5. InvenSense / TDK. *MPU-6000 and MPU-6050 Product Specification & Register Map*.
