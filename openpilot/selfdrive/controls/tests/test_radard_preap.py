"""NotAutopilot: radard with the pre-AP Tesla's 8 Hz Bosch radar"""
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.controls.radard import BOSCH_RADAR_DT, RadarD


class FakeSubMaster:
  def __init__(self):
    self.msgs = {
      'modelV2': log.ModelDataV2.new_message(),
      'carState': car.CarState.new_message(vEgo=20.),
      'radarTracks': car.RadarData.new_message(),
    }
    self.seen = dict.fromkeys(self.msgs, True)
    self.recv_frame = dict.fromkeys(self.msgs, 1)
    self.logMonoTime = dict.fromkeys(self.msgs, 0)
    self.checked = None
    self.valid_services = {'modelV2', 'carState'}  # radarTracks is "late" at 8 Hz

  def __getitem__(self, s):
    return self.msgs[s]

  def all_checks(self, service_list=None):
    self.checked = service_list
    services = self.msgs.keys() if service_list is None else service_list
    return all(s in self.valid_services for s in services)


def radar_frame(d_rel):
  rr = car.RadarData.new_message()
  pts = rr.init('points', 1)
  pts[0].trackId = 1
  pts[0].dRel = d_rel
  pts[0].vRel = 0.
  return rr


def test_slow_radar_filters_each_frame_once():
  sm = FakeSubMaster()
  rd = RadarD(0.0, radar_dt=BOSCH_RADAR_DT)
  assert rd.kalman_params.A[0][1] == BOSCH_RADAR_DT

  rd.update(sm, radar_frame(30.), tracks_updated=True, checked_services=['modelV2', 'carState'])
  track = rd.tracks[1]
  cnt = track.cnt

  # between radar frames the tracks are kept, not re-filtered with the same measurement
  for _ in range(3):
    rd.update(sm, radar_frame(30.), tracks_updated=False, checked_services=['modelV2', 'carState'])
  assert rd.tracks[1] is track and track.cnt == cnt

  rd.update(sm, radar_frame(29.), tracks_updated=True, checked_services=['modelV2', 'carState'])
  assert track.cnt == cnt + 1


def test_slow_radar_validity_ignores_radar_rate():
  sm = FakeSubMaster()
  rd = RadarD(0.0, radar_dt=BOSCH_RADAR_DT)
  rd.update(sm, radar_frame(30.), tracks_updated=True, checked_services=['modelV2', 'carState'])
  assert rd.radar_state_valid
  assert sm.checked == ['modelV2', 'carState']

  # the default checks every service
  rd = RadarD(0.0)
  rd.update(sm, radar_frame(30.))
  assert sm.checked is None and not rd.radar_state_valid
