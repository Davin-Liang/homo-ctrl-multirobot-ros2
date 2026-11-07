import numpy as np
import pytest
from numpy.testing import assert_allclose

from ltv_mpc_sim.transforms import (
    align_angle,
    body_to_map,
    map_to_body,
    wrap_to_pi,
)


def test_body_map_transforms_are_inverse_for_real_and_complex_values():
    theta = 1.1
    velocity = np.array([0.3 + 1e-20j, -0.2])

    mapped = body_to_map(theta, velocity)

    assert_allclose(map_to_body(theta, mapped), velocity, rtol=0.0, atol=1e-15)
    assert np.iscomplexobj(mapped)


def test_typical_quarter_turn_maps_body_x_to_map_y():
    assert_allclose(body_to_map(np.pi / 2.0, [0.4, 0.0]), [0.0, 0.4], atol=1e-15)


def test_align_angle_uses_equivalent_branch_nearest_anchor():
    assert align_angle(-np.pi + 0.1, np.pi - 0.1) == pytest.approx(np.pi + 0.1)


def test_wrap_to_pi_returns_equivalent_principal_angle():
    assert wrap_to_pi(3.0 * np.pi) == pytest.approx(np.pi)
