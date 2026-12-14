"""Automated tests verifying physics conservation, CG math, and PID stability."""

import unittest

from cg_physics import BeamGeometry, CGSimulator


class TestCGSystem(unittest.TestCase):
    def test_balanced_state_has_zero_cg_and_safe_mac(self) -> None:
        sim = CGSimulator()
        self.assertAlmostEqual(sim.cg_pitch_cm(), 0.0, places=5)
        self.assertAlmostEqual(sim.percent_mac(), 30.0, places=2)
        self.assertTrue(sim.is_safe_mac())

    def test_nose_heavy_tilts_negative_and_pid_recovers(self) -> None:
        sim = CGSimulator(vol_fwd_ml=230.0, vol_aft_ml=70.0, mode="PID")
        initial_total = sim.vol_fwd_ml + sim.vol_aft_ml
        sim.run(60.0, dt=0.02)

        self.assertAlmostEqual(sim.vol_fwd_ml + sim.vol_aft_ml, initial_total, places=4)
        self.assertLess(abs(sim.pitch_deg), 0.7)
        self.assertTrue(sim.is_safe_mac())
        self.assertAlmostEqual(sim.vol_fwd_ml, 150.0, delta=6.0)
        self.assertAlmostEqual(sim.vol_aft_ml, 150.0, delta=6.0)

    def test_tail_heavy_recovers_to_level(self) -> None:
        sim = CGSimulator(vol_fwd_ml=70.0, vol_aft_ml=230.0, mode="PID")
        sim.run(60.0, dt=0.02)
        self.assertLess(abs(sim.pitch_deg), 0.7)
        self.assertTrue(sim.is_safe_mac())

    def test_external_nose_cargo_shifts_fluid_aft(self) -> None:
        sim = CGSimulator(
            vol_fwd_ml=150.0,
            vol_aft_ml=150.0,
            payload_mass_g=75.0,
            payload_pos_cm=-20.0,
            mode="PID",
        )
        sim.run(60.0, dt=0.02)
        self.assertLess(abs(sim.pitch_deg), 0.8)
        # Fluid must have moved aft to counter nose cargo
        self.assertGreater(sim.vol_aft_ml, sim.vol_fwd_ml + 40.0)
        self.assertTrue(sim.is_safe_mac())

    def test_tank_safety_bounds_prevent_dry_run_and_overflow(self) -> None:
        sim = CGSimulator(
            geom=BeamGeometry(tank_min_ml=20.0, tank_max_ml=280.0, max_flow_ml_s=5.0),
            vol_fwd_ml=280.0,
            vol_aft_ml=20.0,
            payload_mass_g=300.0,  # Impossible to fully counter
            payload_pos_cm=-24.0,
            mode="PID",
        )
        sim.run(30.0, dt=0.02)
        self.assertGreaterEqual(sim.vol_fwd_ml, 20.0)
        self.assertLessEqual(sim.vol_aft_ml, 280.0)

    def test_pid_beats_bang_bang_on_steady_state_error(self) -> None:
        sim_bb = CGSimulator(vol_fwd_ml=220.0, vol_aft_ml=80.0, mode="BANGBANG")
        trace_bb = sim_bb.run(60.0, dt=0.02)
        bb_err = sum(abs(r["pitch_deg"]) for r in trace_bb[-300:]) / 300.0

        sim_pid = CGSimulator(vol_fwd_ml=220.0, vol_aft_ml=80.0, mode="PID")
        trace_pid = sim_pid.run(60.0, dt=0.02)
        pid_err = sum(abs(r["pitch_deg"]) for r in trace_pid[-300:]) / 300.0

        self.assertLess(pid_err, bb_err)


if __name__ == "__main__":
    unittest.main()
