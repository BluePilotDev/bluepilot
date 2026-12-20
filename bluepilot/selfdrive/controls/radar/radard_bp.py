"""radard with the in-lane nudge (CAN-FD Fords, BPLaneNudge on). RadarD gets radarTracks as stock; raw tracks feed only the nudge.
The radar is read through opendbc's RadarFrontEnd (mrr_tracker.py), which needs the car's speed, yaw rate and Reverse.

radarState stays as stock radard makes it, so the setting changes nothing on the longitudinal side:
  - it is valid on stock radard's services alone (STOCK_SERVICES): the ones only the nudge reads (NUDGE_SERVICES) are
    left out of its checks, so a late carControl or modelDataV2SP can't mark it invalid and raise commIssue;
  - it is published as soon as the model frame comes in, before the radar's CAN frames are read and tracked;
  - the process keeps the core and priority radard.main gives it.
"""
from openpilot.cereal import messaging
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import FordFlags
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.pandad import can_capnp_to_list
from openpilot.bluepilot.selfdrive.controls.radar.mrr_tracker import MrrTracker
from openpilot.bluepilot.selfdrive.controls.radar.lane_nudge import LaneNudge, inputs_from_msgs

PARAM = "BPLaneNudge"
STOCK_SERVICES = ['modelV2', 'carState', 'radarTracks']  # radard.main's, which radarState's validity rests on
NUDGE_SERVICES = ['carControl', 'modelDataV2SP']  # read by the nudge only


def lane_nudge_enabled(CP) -> bool:
  """A CAN-FD Ford with a radar and BPLaneNudge on. Read once, when radard starts."""
  if CP.brand != 'ford' or not (CP.flags & FordFlags.CANFD) or CP.radarUnavailable:
    return False
  return Params().get_bool(PARAM)


def submaster() -> messaging.SubMaster:
  """radard's SubMaster with the nudge's services added, kept out of all_checks(): RadarD.update takes radarState's
  validity from all_checks(), as on stock radard."""
  return messaging.SubMaster(STOCK_SERVICES + NUDGE_SERVICES, poll='modelV2', ignore_alive=NUDGE_SERVICES,
                             ignore_avg_freq=NUDGE_SERVICES, ignore_valid=NUDGE_SERVICES)


def main(CP, CP_SP) -> None:
  """Called from radard.main, after its config_realtime_process: the same core and priority as stock radard."""
  import openpilot.selfdrive.controls.radard as radard

  bus = CanBus(CP).radar
  tracker = MrrTracker(bus, CP.carFingerprint)
  can_sock = messaging.sub_sock('can', conflate=False)
  sm = submaster()
  pm = messaging.PubMaster(['radarState', 'laneNudgeBP'])
  params = Params()
  nudge = LaneNudge()
  nudge_enabled = False
  failed = False  # the policy raised once: logged once, and no nudge for the rest of the drive
  frame = 0
  RD = radard.RadarD(CP, CP_SP, CP.radarDelay)
  cloudlog.warning(f"bp radard: lane nudge, raw MRR radar on bus {bus}")

  while True:
    sm.update()
    # the leads first, as stock radard sends them; the nudge's work after
    RD.update(sm, sm['radarTracks'])
    RD.publish(pm)

    cs = sm['carState']
    reverse = str(cs.gearShifter) == 'reverse'
    for nanos, frames in can_capnp_to_list(messaging.drain_sock_raw(can_sock)):
      tracker.update([(nanos, [f for f in frames if f[2] == bus])], cs.vEgo, cs.yawRate, reverse)
    tracker.cycle()  # a radar that went silent: no tracks, and the radar gate

    if frame % 20 == 0:
      nudge_enabled = params.get_bool(PARAM) and params.get_bool("Blendful")
    frame += 1
    msg = messaging.new_message('laneNudgeBP')
    msg.valid = sm.all_checks(['modelV2', 'carState'])
    ln = msg.laneNudgeBP
    if not failed:
      try:
        o = nudge.update(inputs_from_msgs(sm['carState'], sm['carControl'], sm['modelV2'], sm['modelDataV2SP'],
                                          tracker.side_tracks, tracker.ready))
        ln.enabled = nudge_enabled
        ln.offset, ln.target = o.offset, o.target
        ln.threatSide, ln.state, ln.gate = int(o.threat_side), int(o.state), int(o.gate)
        ln.gapLeft, ln.gapRight = min(o.gap_left, 99.0), min(o.gap_right, 99.0)
        ln.largeLeft, ln.largeRight, ln.room = o.large_left, o.large_right, o.room
        ln.aheadLeft, ln.aheadLeftV = min(o.ahead_left, 99.0), o.ahead_left_v
        ln.aheadRight, ln.aheadRightV = min(o.ahead_right, 99.0), o.ahead_right_v
      except Exception:
        cloudlog.exception("bp radard: lane nudge failed, off until the car restarts")
        failed = True
    if failed:  # an empty message, not enabled and not valid: Blendful and the cluster icon read no offset
      msg = messaging.new_message('laneNudgeBP')
      msg.valid = False
    pm.send('laneNudgeBP', msg)
