"""radard with the in-lane nudge (CAN-FD Fords, BPLaneNudge on). RadarD gets radarTracks as stock; raw tracks feed only the nudge.
The radar is read through opendbc's RadarFrontEnd (mrr_tracker.py), which needs the car's speed, yaw rate and Reverse."""
from openpilot.cereal import car, messaging
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import FordFlags
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.pandad import can_capnp_to_list
from openpilot.bluepilot.selfdrive.controls.radar.mrr_tracker import MrrTracker
from openpilot.bluepilot.selfdrive.controls.radar.lane_nudge import LaneNudge, inputs_from_msgs

PARAM = "BPLaneNudge"


def lane_nudge_enabled(CP, params: Params | None = None) -> bool:
  """A CAN-FD Ford with a radar and BPLaneNudge on. Read once, when radard starts."""
  if CP.brand != 'ford' or not (CP.flags & FordFlags.CANFD) or CP.radarUnavailable:
    return False
  try:
    return (params or Params()).get_bool(PARAM)
  except Exception:
    return False


def main(CP, CP_SP) -> None:
  import openpilot.selfdrive.controls.radard as radard
  config_realtime_process([0, 1, 2, 3], 5)

  bus = CanBus(CP).radar
  tracker = MrrTracker(bus, CP.carFingerprint)
  can_sock = messaging.sub_sock('can', conflate=False)
  sm = messaging.SubMaster(['modelV2', 'carState', 'radarTracks', 'carControl', 'modelDataV2SP'], poll='modelV2')
  pm = messaging.PubMaster(['radarState', 'laneNudgeBP'])
  params = Params()
  nudge = LaneNudge()
  nudge_enabled = False
  frame = 0
  RD = radard.RadarD(CP, CP_SP, CP.radarDelay)
  cloudlog.warning(f"bp radard: lane nudge, raw MRR radar on bus {bus}")

  while True:
    sm.update()
    cs = sm['carState']
    reverse = cs.gearShifter == car.CarState.GearShifter.reverse
    for nanos, frames in can_capnp_to_list(messaging.drain_sock_raw(can_sock)):
      tracker.update([(nanos, [f for f in frames if f[2] == bus])], cs.vEgo, cs.yawRate, reverse)
    RD.update(sm, sm['radarTracks'])
    RD.publish(pm)

    if frame % 20 == 0:
      try:
        nudge_enabled = params.get_bool(PARAM) and params.get_bool("Blendful")
      except Exception:
        nudge_enabled = False
    frame += 1
    msg = messaging.new_message('laneNudgeBP')
    msg.valid = sm.all_checks(['modelV2', 'carState'])
    ln = msg.laneNudgeBP
    try:
      o = nudge.update(inputs_from_msgs(sm['carState'], sm['carControl'], sm['modelV2'], sm['modelDataV2SP'],
                                        tracker.side_tracks, tracker.ready))
      ln.enabled = nudge_enabled
      ln.offset, ln.target = o.offset, o.target
      ln.threatSide, ln.state, ln.gate = o.threat_side, o.state, o.gate
      ln.gapLeft, ln.gapRight = min(o.gap_left, 99.0), min(o.gap_right, 99.0)
      ln.largeLeft, ln.largeRight, ln.room = o.large_left, o.large_right, o.room
    except Exception:
      cloudlog.exception("bp radard: lane nudge failed")
      nudge = LaneNudge()
      ln.enabled = False
      msg.valid = False
    pm.send('laneNudgeBP', msg)
