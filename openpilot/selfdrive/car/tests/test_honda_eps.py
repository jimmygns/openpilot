import threading
from types import SimpleNamespace

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.meps.angle_mode import ANGLE_MODE_PARAM, DECLARED_EPS_PARAM
from opendbc.car.honda.meps.modified_eps import ANGLE_RATE_LIMIT_MAX_DEG_S
from opendbc.car.honda.values import CAR, HondaFlags
from opendbc.car.structs import car
from openpilot.selfdrive.car.honda_eps import (
  REFRESH_NS,
  ModifiedEpsPreferences,
  attach_honda_eps_controller,
  create_honda_fault_publisher,
  prepare_honda_angle_mode,
  read_modified_eps_settings,
  refresh_honda_eps_settings,
)

ANGLE = car.CarParams.SteerControlType.angle
TORQUE = car.CarParams.SteerControlType.torque


class FakeParams:
  def __init__(self, values=None, fail_keys=()):
    self.values = dict(values or {})
    self.fail_keys = set(fail_keys)

  def get(self, key, return_default=False):
    if key in self.fail_keys:
      raise RuntimeError(f"unknown key {key}")
    return self.values.get(key)


def _eps_fw(version: bytes):
  return car.CarParams.CarFw(ecu=car.CarParams.Ecu.eps, fwVersion=version, address=0x18DA30F1, subAddress=0)


def _honda_cp(model, fw: bytes | None = None):
  fw_list = [_eps_fw(fw)] if fw is not None else []
  cp = CarInterface.get_params(model, gen_empty_fingerprint(), fw_list, False, False, False)
  cp.carFw = fw_list
  return cp


def test_prepare_angle_mode_enabled_and_disabled():
  cp = _honda_cp(CAR.HONDA_CLARITY, b"39990+TRW+A020\x00\x00")
  cp = prepare_honda_angle_mode(cp, FakeParams({ANGLE_MODE_PARAM: True}))
  assert cp.steerControlType == ANGLE
  assert cp.flags & HondaFlags.MEPS_ANGLE_MODE
  assert cp.flags & HondaFlags.EPS_MODIFIED

  cp_off = _honda_cp(CAR.HONDA_CLARITY, b"39990+TRW+A020\x00\x00")
  cp_off = prepare_honda_angle_mode(cp_off, FakeParams({ANGLE_MODE_PARAM: False}))
  assert cp_off.steerControlType == TORQUE
  assert not (cp_off.flags & HondaFlags.MEPS_ANGLE_MODE)

  # Unreadable param falls back to default (enabled)
  cp_err = _honda_cp(CAR.HONDA_CLARITY, b"39990+TRW+A020\x00\x00")
  cp_err = prepare_honda_angle_mode(cp_err, FakeParams(fail_keys={ANGLE_MODE_PARAM}))
  assert cp_err.steerControlType == ANGLE


def test_prepare_accord_9g_declaration():
  cp = _honda_cp(CAR.HONDA_ACCORD_9G, None)
  cp = prepare_honda_angle_mode(cp, FakeParams({ANGLE_MODE_PARAM: True, DECLARED_EPS_PARAM: True}))
  assert cp.steerControlType == ANGLE
  assert cp.flags & HondaFlags.EPS_DECLARED
  assert cp.flags & HondaFlags.EPS_MODIFIED
  assert cp.flags & HondaFlags.MEPS_ANGLE_MODE

  cp_undeclared = _honda_cp(CAR.HONDA_ACCORD_9G, None)
  cp_undeclared = prepare_honda_angle_mode(cp_undeclared, FakeParams({ANGLE_MODE_PARAM: True, DECLARED_EPS_PARAM: False}))
  assert cp_undeclared.steerControlType == TORQUE
  assert not (cp_undeclared.flags & (HondaFlags.EPS_DECLARED | HondaFlags.EPS_MODIFIED | HondaFlags.MEPS_ANGLE_MODE))

  cp_err = _honda_cp(CAR.HONDA_ACCORD_9G, None)
  cp_err = prepare_honda_angle_mode(cp_err, FakeParams({ANGLE_MODE_PARAM: True}, fail_keys={DECLARED_EPS_PARAM}))
  assert not (cp_err.flags & HondaFlags.EPS_DECLARED)


def test_modified_eps_preferences_clamp_refresh_and_accord_only_follow():
  params = FakeParams({
    "HondaMinSteerSpeed": 0,
    "HondaEpsAngleRateLimit": 5000,
    "HondaEpsOverrideFollow": True,
  })
  s_other = read_modified_eps_settings(params, follow_car=False)
  assert s_other.min_steer_speed_mph == 0
  assert s_other.angle_rate_limit_deg_s == ANGLE_RATE_LIMIT_MAX_DEG_S
  assert not s_other.override_follow

  s_accord = read_modified_eps_settings(params, follow_car=True)
  assert s_accord.override_follow

  now = [0]
  prefs = ModifiedEpsPreferences(params, clock=lambda: now[0], follow_car=True)
  assert prefs.current().min_steer_speed_mph == 0
  params.values["HondaMinSteerSpeed"] = 7
  now[0] = REFRESH_NS - 1
  assert prefs.current().min_steer_speed_mph == 0
  now[0] = REFRESH_NS
  assert prefs.current().min_steer_speed_mph == 7


def test_attach_controller_and_fault_publisher():
  cp_accord = _honda_cp(CAR.HONDA_ACCORD, b"39990+TVA+A160\x00\x00")
  cp_accord = prepare_honda_angle_mode(cp_accord, FakeParams({ANGLE_MODE_PARAM: True}))
  cc = SimpleNamespace(angle_sender=object(), modified_eps_settings=None)
  ci = SimpleNamespace(CP=cp_accord, CC=cc)
  attach_honda_eps_controller(ci, FakeParams({"HondaEpsOverrideFollow": True}))
  assert isinstance(cc.modified_eps_settings, ModifiedEpsPreferences)
  assert cc.modified_eps_settings.follow_car is True
  assert create_honda_fault_publisher(cp_accord) is not None

  cp_stock = _honda_cp(CAR.HONDA_ACCORD, b"39990-TVA-A160\x00\x00")
  assert create_honda_fault_publisher(cp_stock) is None


def test_background_refresh_prevents_control_loop_reads():
  params = FakeParams({"HondaMinSteerSpeed": 1, "HondaEpsAngleRateLimit": 170})
  now = [0]
  prefs = ModifiedEpsPreferences(params, clock=lambda: now[0], follow_car=False)
  assert prefs.current().min_steer_speed_mph == 1

  # First throttled refresh marks background mode without redundant disk read before REFRESH_NS
  reads = [0]
  orig_get = params.get

  def counting_get(key, return_default=False):
    reads[0] += 1
    return orig_get(key, return_default=return_default)

  params.get = counting_get
  params.values["HondaMinSteerSpeed"] = 5
  now[0] = REFRESH_NS - 1
  prefs.refresh_settings(force=False)
  assert prefs.background is True
  assert reads[0] == 0
  assert prefs.current().min_steer_speed_mph == 1

  # Once REFRESH_NS elapses, background refresh picks up the new value
  now[0] = REFRESH_NS
  prefs.refresh_settings(force=False)
  assert reads[0] > 0
  assert prefs.current().min_steer_speed_mph == 5

  # Control loop never touches params.get again regardless of elapsed time
  def forbidden(*_, **__):
    raise AssertionError("control loop read params from disk")

  params.get = forbidden
  for t in range(REFRESH_NS, 6 * REFRESH_NS, REFRESH_NS // 4):
    now[0] = t
    assert prefs.current().min_steer_speed_mph == 5


def test_refresh_honda_eps_settings_and_card_params_thread(monkeypatch):
  from openpilot.selfdrive.car import card

  # Safe no-ops when controller or modified_eps_settings is absent
  refresh_honda_eps_settings(None)
  refresh_honda_eps_settings(SimpleNamespace(CC=None))
  refresh_honda_eps_settings(SimpleNamespace(CC=SimpleNamespace()))

  calls = []
  ci = SimpleNamespace(CC=SimpleNamespace(modified_eps_settings=SimpleNamespace(refresh_settings=lambda force=True: calls.append(force))))
  refresh_honda_eps_settings(ci)
  assert calls == [False]

  stop = threading.Event()
  refreshed = []
  instance = card.Car.__new__(card.Car)
  instance.params = SimpleNamespace(get_bool=lambda _: False, get=lambda *_, **__: 40)
  instance.CI = ci
  monkeypatch.setattr(card, "refresh_honda_eps_settings", lambda target: refreshed.append(target))
  monkeypatch.setattr(card.time, "sleep", lambda _: stop.set())
  instance.params_thread(stop)
  assert refreshed == [ci]
