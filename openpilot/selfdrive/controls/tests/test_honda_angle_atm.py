from types import SimpleNamespace

from openpilot.cereal import log
from opendbc.car.honda.values import HondaFlags
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LANE_CHANGE_SPEED_MIN
from openpilot.selfdrive.controls.lib.honda_angle_timing import LAT_SMOOTH_SECONDS, lateral_smooth_seconds
from openpilot.selfdrive.modeld.honda_angle_lookahead import (
  KEY,
  angle_manual_lookahead,
  lateral_model_times,
  timed_action_head,
)


class FakeParams:
  def __init__(self, value=None, fail=False):
    self.value = value
    self.fail = fail

  def get(self, key, return_default=False):
    assert key == KEY
    if self.fail:
      raise RuntimeError("missing key")
    return self.value


def test_lateral_smooth_seconds():
  angle_cp = SimpleNamespace(brand="honda", flags=int(HondaFlags.MEPS_ANGLE_MODE))
  torque_cp = SimpleNamespace(brand="honda", flags=int(HondaFlags.EPS_MODIFIED))
  toyota_cp = SimpleNamespace(brand="toyota", flags=int(HondaFlags.MEPS_ANGLE_MODE))

  assert lateral_smooth_seconds(angle_cp, 0.0) == LAT_SMOOTH_SECONDS
  assert lateral_smooth_seconds(torque_cp, 0.0) == 0.0
  assert lateral_smooth_seconds(toyota_cp, 0.0) == 0.0


def test_honda_angle_lookahead():
  honda_angle = SimpleNamespace(brand="honda", steerControlType="angle")
  honda_torque = SimpleNamespace(brand="honda", steerControlType="torque")
  other_angle = SimpleNamespace(brand="tesla", steerControlType="angle")

  assert angle_manual_lookahead(FakeParams(200), honda_angle) == 0.2
  assert angle_manual_lookahead(FakeParams(0), honda_angle) is None
  assert angle_manual_lookahead(FakeParams(203), honda_angle) is None
  assert angle_manual_lookahead(FakeParams(405), honda_angle) is None
  assert angle_manual_lookahead(FakeParams(fail=True), honda_angle) is None
  assert angle_manual_lookahead(FakeParams(200), honda_torque) is None
  assert angle_manual_lookahead(FakeParams(200), other_angle) is None

  timed_model = SimpleNamespace(output_slices={"action": slice(0, 2)}, npy={"action_t": None})
  plan_model = SimpleNamespace(output_slices={"plan": slice(0, 10)}, npy={"action_t": None})
  assert timed_action_head(timed_model) is True
  assert timed_action_head(plan_model) is False

  assert lateral_model_times(0.25, True, 0.3, 0.05, 0.025) == (0.25, 0.25)
  assert lateral_model_times(0.25, False, 0.3, 0.05, 0.025) == (0.3, 0.375)
  assert lateral_model_times(None, True, 0.3, 0.05, 0.025) == (0.3, 0.375)


def test_desire_helper_nudge_torque():
  def cs(blinker=False, pressed=False, torque=0.0):
    return SimpleNamespace(
      vEgo=LANE_CHANGE_SPEED_MIN + 5.0,
      leftBlinker=blinker,
      rightBlinker=False,
      leftBlindspot=False,
      rightBlindspot=False,
      steeringPressed=pressed,
      steeringTorque=torque,
    )

  # Without nudge_torque, raw torque below steeringPressed does not start lane change
  dh_stock = DesireHelper()
  dh_stock.update(cs(blinker=True), True, 0.0)
  assert dh_stock.lane_change_state == log.LaneChangeState.preLaneChange
  dh_stock.update(cs(blinker=True, pressed=False, torque=150.0), True, 0.0)
  assert dh_stock.lane_change_state == log.LaneChangeState.preLaneChange

  # With nudge_torque=120, raw torque > 120 starts lane change in blinker direction
  dh_meps = DesireHelper(nudge_torque=120.0)
  dh_meps.update(cs(blinker=True), True, 0.0)
  assert dh_meps.lane_change_state == log.LaneChangeState.preLaneChange
  dh_meps.update(cs(blinker=True, pressed=False, torque=150.0), True, 0.0)
  assert dh_meps.lane_change_state == log.LaneChangeState.laneChangeStarting
  assert dh_meps.desire == log.Desire.laneChangeLeft
