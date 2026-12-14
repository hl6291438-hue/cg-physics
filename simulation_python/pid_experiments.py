"""Runs comparative science fair experiments: Open-Loop vs Bang-Bang vs PID."""

import csv
from pathlib import Path
from typing import Dict, List, Tuple

from cg_physics import BeamGeometry, CGSimulator, ControlMode


def compute_metrics(trace: List[Dict[str, float]], initial_sign: int, settle_band_deg: float = 1.0) -> Dict[str, float]:
    angles = [row["pitch_deg"] for row in trace]
    times = [row["t"] for row in trace]

    # Settling time: earliest time after which |angle| remains <= settle_band_deg
    settling_time = float("nan")
    for i in range(len(angles)):
        if all(abs(a) <= settle_band_deg for a in angles[i:]):
            settling_time = times[i]
            break

    # Overshoot past 0 deg in the opposite direction of initial disturbance
    if initial_sign < 0:
        overshoot_deg = max(0.0, max(angles))
    else:
        overshoot_deg = max(0.0, -min(angles))

    tail = angles[-int(len(angles) * 0.15) :]
    steady_state_err = sum(abs(a) for a in tail) / len(tail)
    pumped_ml = abs(trace[-1]["vol_fwd_ml"] - trace[0]["vol_fwd_ml"])

    return {
        "settling_time_s": settling_time,
        "overshoot_deg": overshoot_deg,
        "steady_state_err_deg": steady_state_err,
        "final_fwd_ml": trace[-1]["vol_fwd_ml"],
        "final_aft_ml": trace[-1]["vol_aft_ml"],
        "pumped_ml": pumped_ml,
    }


def run_benchmark() -> List[Tuple[str, ControlMode, Dict[str, float], List[Dict[str, float]]]]:
    scenarios = [
        ("Nose-Heavy (225/75 mL)", 225.0, 75.0, 0.0, -18.0),
        ("Tail-Heavy (75/225 mL)", 75.0, 225.0, 0.0, -18.0),
        ("Cargo Shift (75g @ -20cm)", 150.0, 150.0, 75.0, -20.0),
    ]
    modes: List[ControlMode] = ["MANUAL", "BANGBANG", "PID"]
    results = []

    for label, fwd, aft, pay_g, pay_cm in scenarios:
        for mode in modes:
            sim = CGSimulator(
                geom=BeamGeometry(max_flow_ml_s=2.5),
                vol_fwd_ml=fwd,
                vol_aft_ml=aft,
                payload_mass_g=pay_g,
                payload_pos_cm=pay_cm,
                mode=mode,
            )
            # Let beam settle briefly to initial disturbed angle first (2 s in MANUAL)
            saved_mode = sim.mode
            sim.mode = "MANUAL"
            sim.run(2.5, dt=0.02)
            init_angle = sim.pitch_deg
            init_sign = -1 if init_angle < 0 else 1

            # Enable controller for 60 s
            sim.mode = saved_mode
            sim.time_s = 0.0
            trace = sim.run(60.0, dt=0.02)
            metrics = compute_metrics(trace, init_sign)
            metrics["initial_tilt_deg"] = init_angle
            results.append((label, mode, metrics, trace))

    return results


def main() -> None:
    results = run_benchmark()
    print("| Scenario | Mode | Init Tilt (deg) | Settling Time (s) | Overshoot (deg) | Steady Err (deg) | Final Fwd/Aft (mL) |")
    print("| :--- | :--- | :---: | :---: | :---: | :---: | :---: |")

    csv_path = Path(__file__).parent / "experiment_results.csv"
    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["scenario", "mode", "t_s", "pitch_deg", "vol_fwd_ml", "vol_aft_ml", "flow_ml_s", "mac_pct"])

        for label, mode, m, trace in results:
            ts_str = f"{m['settling_time_s']:.1f}" if m["settling_time_s"] == m["settling_time_s"] else "N/A"
            print(
                f"| {label} | {mode} | {m['initial_tilt_deg']:+.2f} | {ts_str} | "
                f"{m['overshoot_deg']:.2f} | {m['steady_state_err_deg']:.2f} | "
                f"{m['final_fwd_ml']:.1f} / {m['final_aft_ml']:.1f} |"
            )
            for row in trace[::5]:  # 0.1 s stride for compact CSV
                writer.writerow([
                    label, mode, row["t"], f"{row['pitch_deg']:.3f}",
                    f"{row['vol_fwd_ml']:.2f}", f"{row['vol_aft_ml']:.2f}",
                    f"{row['flow_ml_s']:.3f}", f"{row['mac_pct']:.2f}",
                ])

    print(f"\nExported time-series dataset to {csv_path}")


if __name__ == "__main__":
    main()
