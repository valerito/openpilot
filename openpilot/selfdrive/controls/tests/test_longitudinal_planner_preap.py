"""NotAutopilot: pre-AP Tesla Model S (Comma Pedal) longitudinal planner behavior on openpilot 1.0"""
import numpy as np
import pytest

from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CAR
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource, get_T_FOLLOW, get_safe_obstacle_distance
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, is_preap_pedal_long
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver


def preap_pedal_CP():
  CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_S_PREAP)
  CP.openpilotLongitudinalControl = True
  CP.pcmCruise = False
  return CP


class PreAPManeuver(Maneuver):
  def evaluate_preap(self):
    self.planner = LongitudinalPlanner(preap_pedal_CP(), init_v=self.v_ego[0])
    self.track = Track(0, float(self.v_lead[0]), KalmanParams(DT_MDL))
    sources = []
    for i in range(len(self.t) - 1):
      self._step(i)
      sources.append(self.planner.mpc.source)
    return sources


@pytest.fixture(autouse=True)
def nap_params():
  params = Params()
  for k, v in (("NAPAutospeed", False), ("NAPAdaptiveAccel", True)):
    params.put_bool(k, v)
  params.put("NAPFollowDistance", 4)
  yield params
  params.put_bool("NAPAutospeed", False)
  params.put("NAPFollowDistance", 4)


def test_preap_detection():
  assert is_preap_pedal_long(preap_pedal_CP())
  CP = preap_pedal_CP()
  CP.pcmCruise = True
  CP.openpilotLongitudinalControl = False
  assert not is_preap_pedal_long(CP)


@pytest.mark.parametrize("autospeed", [False, True])
def test_autospeed_toggle(nap_params, autospeed):
  # the maneuver's model always asks for more acceleration than the ego has, so make it ask to slow down instead
  nap_params.put_bool("NAPAutospeed", autospeed)
  man = PreAPManeuver('', duration=5., initial_speed=20., cruise_values=[20.], breakpoints=[0.])
  man._make_messages_orig = man._make_messages

  def slow_model(i):
    msgs = man._make_messages_orig(i)
    msgs['modelV2'].action.desiredAcceleration = -2.0
    return msgs
  man._make_messages = slow_model

  sources = man.evaluate_preap()
  if autospeed:
    assert LongitudinalPlanSource.e2e in sources
    assert man.v_ego[-1] < 15.
  else:
    # classic ACC: the set speed and leads only, no end-to-end slowdowns
    assert LongitudinalPlanSource.e2e not in sources
    assert man.v_ego[-1] > 19.


@pytest.mark.parametrize("follow_dist", [1, 4, 7])
def test_nap_follow_distance(nap_params, follow_dist):
  nap_params.put("NAPFollowDistance", follow_dist)
  v_lead = 20.
  man = PreAPManeuver('', duration=100., initial_speed=v_lead, lead_relevancy=True, initial_distance_lead=100,
                      speed_lead_values=[v_lead], breakpoints=[0.], cruise_values=[35.])
  man.evaluate_preap()
  gap = man.x_lead[len(man.t) - 1] - man.x_ego[-1]
  t_follow = get_T_FOLLOW(nap_follow_dist=follow_dist)
  assert t_follow == pytest.approx(0.7 + (follow_dist - 1) * 0.2)
  # steady state: the stopped-equivalence terms cancel at equal speeds
  expected = t_follow * v_lead + 6.0  # STOP_DISTANCE
  assert gap == pytest.approx(expected, rel=0.2, abs=1.0)


def test_adaptive_accel_caps_near_lead(nap_params):
  # closing in on a slow lead from far away accelerates hard, but never above the follow limit once close
  from opendbc.car.tesla.preap.constants import ACCEL_PREAP_BP, ACCEL_PREAP_FOLLOW
  man = PreAPManeuver('', duration=30., initial_speed=5., lead_relevancy=True, initial_distance_lead=20,
                      speed_lead_values=[12.], breakpoints=[0.], cruise_values=[30.])
  man.evaluate_preap()
  d_rel = man.x_lead[:len(man.t)] - man.x_ego
  # fully capped below 1.2x the safe distance, blended up to 1.5x
  close = d_rel < 1.2 * get_safe_obstacle_distance(man.v_ego, get_T_FOLLOW(nap_follow_dist=4))
  assert np.any(close)
  limits = np.interp(man.v_ego, ACCEL_PREAP_BP, ACCEL_PREAP_FOLLOW)
  # a_ego[i + 1] is planned at step i
  assert np.all(man.a_ego[1:][close[:-1]] <= limits[:-1][close[:-1]] + 1e-3)
