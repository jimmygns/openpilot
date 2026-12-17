"""Honda ATM angle-mode model-curvature smoothing: 0.1 s.

modeld low-passes the model's curvature over LAT_SMOOTH_SECONDS and adds the same time to the delay it tells
the model and controlsd. Stock openpilot uses 0.0 s (for action-head models that smooth internally); the
modified-EPS angle mode was tuned with 0.1 s, so an angle-mode Honda keeps 0.1 s.
"""
from opendbc.car.honda.values import HondaFlags

LAT_SMOOTH_SECONDS = 0.1


def lateral_smooth_seconds(CP, default: float) -> float:
  """controlsd, modeld: the model-curvature smoothing (and matching delay) for this car."""
  return LAT_SMOOTH_SECONDS if (CP.brand == "honda" and bool(CP.flags & HondaFlags.MEPS_ANGLE_MODE)) else default
