"""Steering Prediction Time: an absolute lateral action horizon for a Honda in angle mode.

Setting HondaAngleLookaheadMs (INT, default 0 = runner's own timing), 5-400 ms in steps of 5, read once
when modeld starts (offroad-only).

Applies only when all of these hold, otherwise every model input is unchanged:
  - the car is a Honda steering by angle (Angle Mode on, an angle-capable EPS image)
  - the setting is a valid value (5..400, step 5)
  - the running model has a timed action head: it outputs an action and takes an action_t input
Then lateral_model_times returns (manual, manual).
"""
KEY = "HondaAngleLookaheadMs"
VALID_MS = range(5, 401, 5)


def angle_manual_lookahead(params, CP) -> float | None:
  """Final lateral action horizon in seconds, or None to retain the runner's timing."""
  if CP.brand != "honda" or CP.steerControlType != "angle":
    return None
  try:
    ms = params.get(KEY, return_default=True)
  except Exception:  # params library built before this key: treat as off
    return None
  return ms / 1000 if type(ms) is int and ms in VALID_MS else None


def timed_action_head(model) -> bool:
  """The model outputs an action and takes an action_t input."""
  slices = getattr(model, "output_slices", None)
  npy = getattr(model, "npy", None)
  return isinstance(slices, dict) and "action" in slices and isinstance(npy, dict) and "action_t" in npy


def lateral_model_times(manual: float | None, timed_head: bool, lat_delay: float,
                        frame_delay: float, action_delay: float) -> tuple[float, float]:
  """(lateral delay, action_t lateral horizon) for this frame."""
  if manual is not None and timed_head:
    return manual, manual
  return lat_delay, lat_delay + frame_delay + action_delay
