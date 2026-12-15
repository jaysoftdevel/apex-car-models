"""Fit the steel closing panel between the Gritline's rear glazing units."""

from math import pi, sin


def close_rear_quarter_pillar(patch, profile, side, paint, glazing_start):
    """Continue the side profile from the hatch surround to the glass seal."""
    def skin(u, v):
        x, y, z = profile(glazing_start * u, v, side)
        crown = .0025 * sin(pi * u) * sin(pi * v)
        return x + side * crown, y, z

    return patch('Stamped rear quarter glazing pillar', 'body', skin, 7, 22,
                 paint, reverse=side > 0)
