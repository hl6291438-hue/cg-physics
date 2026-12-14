# Automated Aircraft Center of Gravity (CG) Balancing System

A complete science fair engineering project package modeled after aircraft fuel-trim systems (such as those on the Concorde, Airbus A380, and Boeing 747-400/8). The system detects tilt/imbalance using an Inertial Measurement Unit (IMU) and automatically pumps colored fluid between forward/aft (and optionally port/starboard) chambers using a closed-loop PID controller to return the Center of Gravity (CG) inside the safe balance envelope.

## Project Structure

```text
automated-cg-science-fair/
├── README.md                                 # Overview, quick start, and GitHub setup
├── docs/
│   ├── 01_project_plan.md                    # 6-week schedule, engineering design & aviation background
│   ├── 02_bill_of_materials.md               # Budget-friendly parts list (~$55-$95) & sourcing tips
│   ├── 03_wiring_and_assembly.md             # Pinouts, schematics, mechanical build & calibration
│   └── 04_formal_science_fair_report.md      # Complete formal report template, physics math & display guide
├── firmware/
│   └── cg_balancer/
│       ├── cg_balancer.ino                   # Arduino / ESP32 main control loop & telemetry
│       ├── config.h                          # Pin mapping, tank geometry & PID tuning constants
│       ├── pid_controller.h                  # Anti-windup PID controller with deadband
│       └── cg_estimator.h                    # Torque/CG math & fluid volume state tracking
├── simulator/
│   ├── index.html                            # Interactive Science Fair Display & CG Simulator
│   ├── styles.css                            # Aviation-inspired dark/high-contrast UI
│   ├── physics.js                            # Rigid-body + fluid transfer physics & PID engine
│   └── app.js                                # Interactive chamber controls, charts & Web Serial link
└── simulation_python/
    ├── cg_physics.py                         # Python rigid-body & pump transfer physics engine
    ├── pid_experiments.py                    # Benchmark script comparing Open-Loop vs Bang-Bang vs PID
    └── test_cg_system.py                     # Automated unit & integration tests
```

## Quick Start

### 1. Run the Interactive Science Fair Display (No Hardware Required)
Open `simulator/index.html` in any modern web browser (Chrome or Edge recommended if you want to connect physical hardware via Web Serial), or serve locally:

```bash
cd simulator
python3 -m http.server 8080
```
Then visit `http://localhost:8080` in your browser. Visitors can:
- Add or remove fluid in each chamber (Forward, Aft, and optional Port/Starboard) using sliders or `+25 mL` / `-25 mL` buttons.
- Add an external payload weight anywhere along the beam to simulate cargo/passenger shift.
- Toggle **Auto-CG Control** ON/OFF to watch the PID controller pump fluid to restore level balance.
- View real-time **CG Position**, **Safe CG Envelope**, **Pitch/Roll Angle**, and **Pump Flow Graphs**.

### 2. Run the Python Physics Simulation & Tests
```bash
cd simulation_python
python3 -m unittest test_cg_system.py -v
python3 pid_experiments.py
```

### 3. Upload Firmware to Physical Model
Open `firmware/cg_balancer/cg_balancer.ino` in the Arduino IDE (v2.x recommended), install the `Adafruit MPU6050` (or `MPU6050` / `Wire`) library, configure `config.h` for your board (`ESP32` or `Arduino Uno/Nano`), and upload.

## Linking This Project to Your GitHub Account

See the bottom of [README.md](README.md#pushing-to-github) or run:

```bash
cd /Users/henry/.gemini/antigravity/scratch/automated-cg-science-fair
git init
git config user.name "Your Name"
git config user.email "your-gmail@gmail.com"
git add .
git commit -m "Initial science fair automated CG project package"
```
Then create a new repository on GitHub (signed in with your Gmail-linked GitHub account) and push:
```bash
git remote add origin https://github.com/<YOUR_USERNAME>/automated-cg-science-fair.git
git push -u origin main
```
