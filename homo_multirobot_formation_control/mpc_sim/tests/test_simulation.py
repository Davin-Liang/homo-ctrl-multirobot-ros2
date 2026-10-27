import sys
from pathlib import Path

import numpy as np
from numpy.testing import assert_allclose


PACKAGE_PARENT = Path(__file__).resolve().parents[2]
if str(PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_PARENT))

from mpc_sim.scenarios import (
    make_circle_scenario,
    make_circle_spin_scenario,
    make_circle_far3_scenario,
    make_circle_large_initial_separation_scenario,
    make_curve_scenario,
    make_static_scenario,
    make_straight_scenario,
)
from mpc_sim.run_experiments import run_all
from mpc_sim.simulation import default_config, run_case, strict_default_config


def test_scenarios_expose_static_straight_and_curved_leader_inputs():
    assert make_static_scenario().leader_command_at(0.0).shape == (3,)
    assert make_straight_scenario().leader_command_at(1.0)[0] > 0.0
    assert abs(make_curve_scenario().leader_command_at(1.0)[2]) > 0.0


def test_circle_scenario_uses_configured_map_frame_tangential_command():
    scenario = make_circle_scenario()
    assert scenario.name == "circle"
    assert_allclose(scenario.leader_command_at(0.0), [0.0, 0.5, 0.25])
    assert_allclose(
        scenario.leader_command_at(2.0 * np.pi), [-0.5, 0.0, 0.25], atol=1e-12
    )


def test_circle_spin_scenario_combines_circle_translation_and_independent_yaw_spin():
    scenario = make_circle_spin_scenario()
    assert scenario.name == "circle_spin"
    assert scenario.duration == 32.0
    assert_allclose(scenario.offset_map, [-1.0, 0.0, 0.0])
    assert_allclose(scenario.initial_error, [1.0, -0.6, 0.45, 0.0, 0.0, 0.0])
    assert_allclose(scenario.leader_command_at(0.0), [0.0, 0.5, 0.5])
    assert_allclose(
        scenario.leader_command_at(2.0 * np.pi), [-0.5, 0.0, 0.5], atol=1e-12
    )


def test_far3_circle_uses_three_meter_map_offset_and_same_leader_circle():
    far = make_circle_far3_scenario()
    base = make_circle_scenario()
    assert far.name == "circle_far3"
    assert_allclose(far.offset_map, [-3.0, 0.0, 0.0])
    assert_allclose(far.leader_command_at(4.0), base.leader_command_at(4.0))


def test_large_initial_separation_keeps_target_offset_and_sets_three_meter_start():
    scenario = make_circle_large_initial_separation_scenario()
    assert_allclose(scenario.offset_map, [-1.0, 0.0, 0.0])
    assert_allclose(scenario.initial_error, [-2.0, 0.0, 0.45, 0.0, 0.0, 0.0])
    assert_allclose(scenario.offset_map + scenario.initial_error[:3], [-3.0, 0.0, 0.45])


def test_large_initial_separation_accepts_ten_meter_start_distance():
    scenario = make_circle_large_initial_separation_scenario(initial_distance=10.0)
    assert_allclose(scenario.offset_map + scenario.initial_error[:3], [-10.0, 0.0, 0.45])
    assert_allclose(scenario.initial_error[:2], [-9.0, 0.0])


def test_zero_state_is_invariant_for_delay_aware_closed_loop():
    scenario = make_static_scenario(initial_error=np.zeros(6), duration=0.5)
    log = run_case(scenario, controller_delay_steps=6, plant_delay_steps=6, config=default_config())
    assert_allclose(log.error, 0.0, atol=1e-7)
    assert set(log.statuses) <= {"optimal", "optimal_inaccurate"}


def test_recorded_sent_follower_commands_obey_amplitude_and_slew_limits():
    log = run_case(
        make_straight_scenario(duration=8.0), 6, 6, config=strict_default_config()
    )
    assert np.all(log.sent_follower <= log.input_max + 1e-8)
    assert np.all(log.sent_follower >= log.input_min - 1e-8)
    assert np.all(np.abs(np.diff(log.sent_follower, axis=0)) <= log.slew_max + 1e-8)


def test_circle_spin_closed_loops_keep_constraints_and_are_registered(tmp_path):
    scenario = make_circle_spin_scenario(duration=2.0)
    for controller_delay_steps in (0, 6):
        log = run_case(
            scenario,
            controller_delay_steps=controller_delay_steps,
            plant_delay_steps=6,
            config=default_config(),
        )
        assert np.all(log.sent_follower <= log.input_max + 1e-8)
        assert np.all(log.sent_follower >= log.input_min - 1e-8)
        assert np.all(np.abs(np.diff(log.sent_follower, axis=0)) <= log.slew_max + 1e-8)
        assert set(log.statuses) <= {"optimal", "optimal_inaccurate"}

    output = run_all(tmp_path / "circle_spin", duration_scale=0.01)
    assert (output / "circle_spin_ordinary_mpc" / "metrics.csv").is_file()
    assert (output / "circle_spin_delay_aware" / "metrics.csv").is_file()
    summary = (output / "experiment_summary.md").read_text()
    assert "| circle_spin_ordinary_mpc | 0 | 6 |" in summary
    assert "| circle_spin_delay_aware | 6 | 6 |" in summary
