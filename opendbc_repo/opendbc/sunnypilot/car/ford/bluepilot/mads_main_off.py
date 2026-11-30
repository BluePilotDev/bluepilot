"""BluePilot (bp-full): on TRON Fords, one press of cruise main on/off while in MADS turns everything off.

On a 2021-23 F-150, main pressed with cruise in standby (CcStat_D_Actl 3) turns cruise off (3 -> 0), and MADS ends
with it (ACC main falls). On a TRON F-150 the same press engages Ford's ACC instead (3 -> 4/5), or is refused below
about 10 mph or while braking (stays 3), and never turns cruise off. So in MADS (steering only, openpilot not engaged)
the driver could leave only with the lane button, or with main twice.

Here, on TRON only, a main press while MADS is on, openpilot is not engaged and cruise is in standby:
- if the truck engages ACC, the engage is hidden from openpilot (no engagement, no chime, no set-speed press) and
  Ford's own "Off" button (CcButtnOffPress) is pressed on both buses, as cancel/resume are, until cruise reads off.
  Cruise off ends MADS as on the 2021-23 F-150 (cruiseState.available falls; the panda's ACC main falls).
- if the truck refuses (cruise stays in standby), MADS is turned off with a lane-button event; cruise stays in
  standby, the furthest the truck allows.
If cruise has not gone off by the end of the window, nothing is hidden any more and the engage goes on as before.

The car state calls update_carstate() each frame, before the cruise state is used; the car controller calls
update_controller(), which also tells the car state whether MADS is on with openpilot not engaged.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.ford import fordcan
from opendbc.car.ford.values import CarControllerParams, FordFlags

ButtonType = structs.CarState.ButtonEvent.Type

CC_STAT_OFF = 0
CC_STAT_STANDBY = 3
CC_STAT_ACTIVE = (4, 5)
# the truck answers a main press within 0.05-0.2 s (route 634698bbb99ebee3|0000000b, 17 presses in standby)
REFUSED_FRAMES = 50   # still in standby 0.5 s after the press: refused
WINDOW_FRAMES = 100   # 1 s after the press: stop hiding the engage and stop pressing Off


class MadsMainOffExt:
  def __init__(self, CP):
    self.tron = bool(CP.flags & FordFlags.TRON)
    self.mads_only = False   # from the controller's last frame: MADS on, openpilot not engaged
    self.main_prev = False
    self.main_pressed = False
    self.cc_stat = CC_STAT_OFF
    self.frames = -1         # frames since the press that armed it; -1 = not armed
    self.button_events: list[structs.CarState.ButtonEvent] = []

  def update_carstate(self, ret: structs.CarState, cp) -> None:
    self.button_events = []
    if not self.tron:
      return
    self.main_pressed = bool(cp.vl["Steering_Data_FD1"]["CcButtnOnOffPress"])
    self.cc_stat = int(cp.vl["EngBrakeData"]["CcStat_D_Actl"])
    rising = self.main_pressed and not self.main_prev
    self.main_prev = self.main_pressed

    if rising and self.frames < 0 and self.mads_only and self.cc_stat == CC_STAT_STANDBY:
      self.frames = 0
    if self.frames < 0:
      return

    self.frames += 1
    if self.cc_stat == CC_STAT_OFF or self.frames > WINDOW_FRAMES:
      self.frames = -1  # done (cruise off, so MADS ends with it), or the truck ignored Off: as before from here
    elif self.cc_stat in CC_STAT_ACTIVE:
      ret.cruiseState.enabled = False  # the truck's engage is hidden while Off is pressed
    elif self.frames >= REFUSED_FRAMES:
      # the truck refused (slow or braking): cruise stays in standby, steering goes off
      if self.mads_only:
        self.button_events = [structs.CarState.ButtonEvent(pressed=True, type=ButtonType.lkas),
                              structs.CarState.ButtonEvent(pressed=False, type=ButtonType.lkas)]
      self.frames = -1

  def update_controller(self, CC, CC_SP, CS, packer, CAN, frame: int) -> list[CanData]:
    if not self.tron:
      return []
    self.mads_only = bool(CC_SP.mads.enabled) and not CC.enabled
    # press Off once the driver has let go of main, while the truck still reads its engage
    if self.frames < 0 or self.cc_stat not in CC_STAT_ACTIVE or self.main_pressed:
      return []
    if frame % CarControllerParams.BUTTONS_STEP != 0:
      return []
    stock = {**CS.buttons_stock_values, "CcButtnOffPress": 1}
    return [fordcan.create_button_msg(packer, CAN.camera, stock),
            fordcan.create_button_msg(packer, CAN.main, stock)]
