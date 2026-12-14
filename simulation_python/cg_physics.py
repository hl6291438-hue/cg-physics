"""Physics and closed-loop control model for the Automated Aircraft CG System."""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Literal, Optional

ControlMode = Literal["MANUAL", "BANGBANG", "PID"]
G_ACCEL = 9.81


@dataclass
class BeamGeometry:
    """Physical parameters matching the benchtop science fair prototype."""

    arm_pitch_m: float = 0.22
    arm_roll_m: float = 0.16
    beam_mass_kg: float = 0.42
    beam_cg_drop_m: float = 0.022
    fluid_drop_m: float = 0.015
    inertia_beam_kg_m2: float = 0.014
    damping_n_m_s: float = 0.032
    tank_min_ml: float = 20.0
    tank_max_ml: float = 280.0
    max_angle_deg: float = 18.0
    max_flow_ml_s: float = 2.5
    chord_cm: float = 14.0
    mac_le_cm: float = -4.2
    safe_mac_min_pct: float = 18.0
    safe_mac_max_pct: float = 36.0


@dataclass
class PIDController:
    """PID controller with anti-windup, deadband, and derivative-on-measurement."""

    kp: float = 0.16
    ki: float = 0.02
    kd: float = 0.05
    deadband_deg: float = 0.4
    integral_limit: float = 0.45
    _integral: float = 0.0
    _prev_meas: Optional[float] = None

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_meas = None

    def update(self, mode: ControlMode, setpoint_deg: float, meas_deg: float, dt: float) -> float:
        if mode == "MANUAL" or dt <= 0.0:
            return 0.0

        error = setpoint_deg - meas_deg
        if abs(error) <= self.deadband_deg:
            self._integral *= 0.92
            self._prev_meas = meas_deg
            return 0.0

        if mode == "BANGBANG":
            self._prev_meas = meas_deg
            return 1.0 if error > 0.0 else -1.0

        p_term = self.kp * error
        d_meas = 0.0 if self._prev_meas is None else (meas_deg - self._prev_meas) / dt
        d_term = -self.kd * d_meas
        self._prev_meas = meas_deg

        tentative = p_term + self.ki * self._integral + d_term
        sat_high = tentative >= 1.0 and error > 0.0
        sat_low = tentative <= -1.0 and error < 0.0
        if not sat_high and not sat_low:
            self._integral += error * dt
            max_i = (self.integral_limit / self.ki) if self.ki > 1e-4 else 0.0
            self._integral = max(-max_i, min(max_i, self._integral))

        output = p_term + self.ki * self._integral + d_term
        return max(-1.0, min(1.0, output))


@dataclass
class CGSimulator:
    """Simulates fluid transfer, rotational dynamics, and CG telemetry."""

    geom: BeamGeometry = field(default_factory=BeamGeometry)
    pitch_ctrl: PIDController = field(default_factory=PIDController)
    vol_fwd_ml: float = 150.0
    vol_aft_ml: float = 150.0
    payload_mass_g: float = 0.0
    payload_pos_cm: float = -18.0
    pitch_deg: float = 0.0
    pitch_vel_dps: float = 0.0
    target_pitch_deg: float = 0.0
    mode: ControlMode = "PID"
    flow_pitch_ml_s: float = 0.0
    time_s: float = 0.0

    def cg_pitch_cm(self) -> float:
        m_fwd = self.vol_fwd_ml / 1000.0
        m_aft = self.vol_aft_ml / 1000.0
        m_pay = self.payload_mass_g / 1000.0
        total_mass = self.geom.beam_mass_kg + m_fwd + m_aft + m_pay
        moment = (m_aft - m_fwd) * self.geom.arm_pitch_m + m_pay * (self.payload_pos_cm / 100.0)
        return (moment / total_mass) * 100.0

    def percent_mac(self) -> float:
        return ((self.cg_pitch_cm() - self.geom.mac_le_cm) / self.geom.chord_cm) * 100.0

    def is_safe_mac(self) -> bool:
        mac = self.percent_mac()
        return self.geom.safe_mac_min_pct <= mac <= self.geom.safe_mac_max_pct

    def _apply_pitch_transfer(self, requested_flow_ml_s: float, dt: float) -> float:
        if abs(requested_flow_ml_s) < 1e-3:
            return 0.0
        dv = requested_flow_ml_s * dt
        if dv > 0.0:
            # Positive flow moves fluid Aft -> Fwd
            max_move = min(
                self.vol_aft_ml - self.geom.tank_min_ml,
                self.geom.tank_max_ml - self.vol_fwd_ml,
            )
            if max_move <= 1e-4:
                return 0.0
            actual = min(dv, max_move)
            self.vol_aft_ml -= actual
            self.vol_fwd_ml += actual
            return actual / dt
        else:
            # Negative flow moves fluid Fwd -> Aft
            max_move = min(
                self.vol_fwd_ml - self.geom.tank_min_ml,
                self.geom.tank_max_ml - self.vol_aft_ml,
            )
            if max_move <= 1e-4:
                return 0.0
            actual = min(-dv, max_move)
            self.vol_fwd_ml -= actual
            self.vol_aft_ml += actual
            return -actual / dt

    def step(self, dt: float = 0.02) -> None:
        cmd = 0.0
        if self.mode != "MANUAL":
            cmd = -self.pitch_ctrl.update(self.mode, self.target_pitch_deg, self.pitch_deg, dt)

        self.flow_pitch_ml_s = self._apply_pitch_transfer(cmd * self.geom.max_flow_ml_s, dt)

        m_fwd = self.vol_fwd_ml / 1000.0
        m_aft = self.vol_aft_ml / 1000.0
        m_pay = self.payload_mass_g / 1000.0

        theta_rad = math.radians(self.pitch_deg)
        omega_rad = math.radians(self.pitch_vel_dps)

        imbalance_kg_m = (m_aft - m_fwd) * self.geom.arm_pitch_m + m_pay * (self.payload_pos_cm / 100.0)
        restoring_kg_m = (
            self.geom.beam_mass_kg * self.geom.beam_cg_drop_m
            + (m_fwd + m_aft + m_pay) * self.geom.fluid_drop_m
        )

        torque = (
            imbalance_kg_m * G_ACCEL * math.cos(theta_rad)
            - restoring_kg_m * G_ACCEL * math.sin(theta_rad)
            - self.geom.damping_n_m_s * omega_rad
        )

        inertia = (
            self.geom.inertia_beam_kg_m2
            + (m_fwd + m_aft) * (self.geom.arm_pitch_m ** 2)
            + m_pay * ((self.payload_pos_cm / 100.0) ** 2)
        )

        alpha_rad = torque / inertia
        next_omega = omega_rad + alpha_rad * dt
        next_theta_deg = self.pitch_deg + math.degrees(next_omega) * dt

        if next_theta_deg > self.geom.max_angle_deg:
            next_theta_deg = self.geom.max_angle_deg
            if next_omega > 0.0:
                next_omega = 0.0
        elif next_theta_deg < -self.geom.max_angle_deg:
            next_theta_deg = -self.geom.max_angle_deg
            if next_omega < 0.0:
                next_omega = 0.0

        self.pitch_deg = next_theta_deg
        self.pitch_vel_dps = math.degrees(next_omega)
        self.time_s += dt

    def run(self, duration_s: float, dt: float = 0.02) -> List[Dict[str, float]]:
        steps = int(round(duration_s / dt))
        trace: List[Dict[str, float]] = []
        for _ in range(steps):
            self.step(dt)
            trace.append(
                {
                    "t": round(self.time_s, 3),
                    "pitch_deg": self.pitch_deg,
                    "vol_fwd_ml": self.vol_fwd_ml,
                    "vol_aft_ml": self.vol_aft_ml,
                    "flow_ml_s": self.flow_pitch_ml_s,
                    "cg_cm": self.cg_pitch_cm(),
                    "mac_pct": self.percent_mac(),
                }
            )
        return trace
