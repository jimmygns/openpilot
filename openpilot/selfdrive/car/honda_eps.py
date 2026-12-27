"""Startup and live-settings wiring for Honda ATM modified-EPS angle mode."""
import math
import time

from opendbc.car.honda.meps.angle_mode import ANGLE_MODE_PARAM, DECLARED_EPS_PARAM, apply_angle_mode, declare_angle_eps
from opendbc.car.honda.meps.fault_text import FaultTextPublisher
from opendbc.car.honda.meps.modified_eps import (
  ANGLE_RATE_LIMIT_MAX_DEG_S,
  DEFAULT_SETTINGS,
  ModifiedEpsSettings,
  modified_eps,
)

ANGLE_MODE_DEFAULT = True
REFRESH_NS = 1_000_000_000


def angle_mode_requested(params) -> bool:
  try:
    value = params.get(ANGLE_MODE_PARAM, return_default=True)
  except Exception:  # unknown key (params library not rebuilt) or unreadable file
    return ANGLE_MODE_DEFAULT
  return ANGLE_MODE_DEFAULT if value is None else bool(value)


def angle_eps_declared(params) -> bool:
  try:
    return bool(params.get(DECLARED_EPS_PARAM, return_default=True))
  except Exception:  # unknown key (params library not rebuilt) or unreadable file: default off
    return False


def prepare_honda_angle_mode(cp, params):
  """Configure Honda MEPS angle mode before CarInterface creation."""
  return apply_angle_mode(declare_angle_eps(cp, angle_eps_declared(params)), angle_mode_requested(params))


def _number(params, key, fallback, lo, hi):
  try:
    value = float(params.get(key, return_default=True))
  except (TypeError, ValueError, OverflowError, RuntimeError):
    return fallback
  return min(max(value, lo), hi) if math.isfinite(value) else fallback


def _flag(params, key, fallback):
  try:
    value = params.get(key, return_default=True)
  except (TypeError, ValueError, OverflowError, RuntimeError):
    return fallback
  if value is None:
    return fallback
  if isinstance(value, (bytes, str)):
    return value in (b"1", "1")
  return bool(value)


def read_modified_eps_settings(params, follow_car: bool = False) -> ModifiedEpsSettings:
  # Follow Wheel During Override is validated on the Accord only; other angle cars run with it off
  d = DEFAULT_SETTINGS
  return ModifiedEpsSettings(
    min_steer_speed_mph=int(_number(params, "HondaMinSteerSpeed", d.min_steer_speed_mph, 0, 45)),
    angle_rate_limit_deg_s=min(
      _number(params, "HondaEpsAngleRateLimit", d.angle_rate_limit_deg_s, 0.0, ANGLE_RATE_LIMIT_MAX_DEG_S),
      ANGLE_RATE_LIMIT_MAX_DEG_S,
    ),
    override_follow=bool(follow_car) and _flag(params, "HondaEpsOverrideFollow", True),
  )


class ModifiedEpsPreferences:
  def __init__(self, params, clock=time.monotonic_ns, follow_car: bool = False):
    self.params = params
    self.clock = clock
    self.follow_car = bool(follow_car)
    self.value = read_modified_eps_settings(params, self.follow_car)
    self.read_ns = clock()
    self.background = False

  def refresh_settings(self, force: bool = True) -> None:
    """card's settings thread: from the first call on, the control loop only uses the last value and never reads disk."""
    self.background = True
    now = self.clock()
    if force or now - self.read_ns >= REFRESH_NS:
      self.value = read_modified_eps_settings(self.params, self.follow_car)
      self.read_ns = now

  def current(self) -> ModifiedEpsSettings:
    if self.background:
      return self.value
    now = self.clock()
    if now - self.read_ns >= REFRESH_NS:
      self.value = read_modified_eps_settings(self.params, self.follow_car)
      self.read_ns = now
    return self.value


def attach_honda_eps_controller(CI, params) -> None:
  controller = getattr(CI, "CC", None)
  cp = getattr(CI, "CP", None)
  if controller is not None and cp is not None and cp.brand == "honda" and getattr(controller, "angle_sender", None) is not None:
    controller.modified_eps_settings = ModifiedEpsPreferences(params, follow_car=str(cp.carFingerprint) == "HONDA_ACCORD")


def refresh_honda_eps_settings(CI) -> None:
  controller = getattr(CI, "CC", None)
  source = getattr(controller, "modified_eps_settings", None)
  if source is not None:
    source.refresh_settings(force=False)


def create_honda_fault_publisher(CP) -> FaultTextPublisher | None:
  return FaultTextPublisher() if modified_eps(CP) else None
