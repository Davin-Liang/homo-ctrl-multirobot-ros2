"""Planar frame transforms and continuous-angle helpers."""

import numpy as np


def rotation(theta):
    """Return the planar body-to-map rotation while preserving numeric dtype."""
    cosine, sine = np.cos(theta), np.sin(theta)
    return np.array([[cosine, -sine], [sine, cosine]])


def body_to_map(theta, velocity):
    """Rotate a two-dimensional body-frame vector into the map frame."""
    return rotation(theta) @ np.asarray(velocity)


def map_to_body(theta, velocity):
    """Rotate a two-dimensional map-frame vector into the body frame."""
    return rotation(theta).T @ np.asarray(velocity)


def wrap_to_pi(angle):
    """Return an equivalent angle on the principal [-pi, pi] branch."""
    return np.arctan2(np.sin(angle), np.cos(angle))


def align_angle(reference, anchor):
    """Return the branch of reference nearest to the continuous anchor angle."""
    return anchor + wrap_to_pi(reference - anchor)
