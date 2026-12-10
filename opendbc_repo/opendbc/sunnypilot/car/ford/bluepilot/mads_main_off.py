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
from opendbc.car.ford.values import CAR, CarControllerParams, FordFlags

ButtonType = structs.CarState.ButtonEvent.Type

CC_STAT_OFF = 0
CC_STAT_STANDBY = 3
CC_STAT_ACTIVE = (4, 5)
# the truck answers a main press within 0.05-0.2 s (17 presses in standby on a logged drive)
REFUSED_FRAMES = 50   # still in standby 0.5 s after the press: refused
WINDOW_FRAMES = 100   # 1 s after the press: stop hiding the engage and stop pressing Off

# TRON vehicles whose steering-wheel switches (Steering_Data_FD1, 0x083) sit on HS2 instead of FD3:
# a CcButtnOffPress injected on FD3 never reaches the PCM, so cancel goes through the camera on 0x3E0 (0x81F)
# to drop ACC from active (4/5) back to standby (3), then a lane-button event ends MADS cleanly
HS2_SCCM_CARS = {
  CAR.FORD_BRONCO_SPORT_MK1_5,
  CAR.FORD_MAVERICK_MK1_5,
  CAR.FORD_MUSTANG_MACH_E_MK1_5,
  CAR.FORD_MUSTANG_MK7,
}


# ---- plain-English guide ----
# One press of cruise main on/off while in MADS (lateral only, cruise in standby) turns everything off on TRON.
# On FD3-SCCM trucks (F-150, Expedition, Super Duty, Explorer) it sends CcButtnOffPress on 0x083 until CcStat_D_Actl
# drops to 0 (Off). On HS2-SCCM vehicles (Maverick, Bronco Sport, Mach-E, Mustang) 0x083 cannot reach PCM, so it
# asks CarController.tron_acc_cancel to drop ACC to standby (3) via 0x3E0 (0x81F) and emits a lane-button event to
# end MADS as soon as cruise returns to standby.
# ---------------------------------
class MadsMainOffExt:
  def __init__(self, CP):
    self.tron = bool(CP.flags & FordFlags.TRON)  # only TRON platforms engage ACC on a standby main press
    self.hs2_sccm = self.tron and getattr(CP, "carFingerprint", None) in HS2_SCCM_CARS  # 0x083 sits on HS2, blocked from PCM
    self.mads_only = False   # from the controller's last frame: MADS on, openpilot not engaged
    self.main_prev = False
    self.main_pressed = False
    self.cc_stat = CC_STAT_OFF
    self.frames = -1         # frames since the press that armed it; -1 = not armed
    self.seen_active = False  # HS2-SCCM: PCM engaged (4/5) after the press, waiting for 0x3E0 to drop it to standby (3)
    self.cancel_acc = False   # HS2-SCCM: asks CarController.tron_acc_cancel to send 0x3E0 0x81F=0 on bus 2
    self.button_events: list[structs.CarState.ButtonEvent] = []

  def _disarm(self) -> None:
    self.frames = -1  # disarm state machine
    self.seen_active = False  # clear active-seen latch
    self.cancel_acc = False  # stop requesting 0x3E0 cancel

  def update_carstate(self, ret: structs.CarState, cp, acc_adaptive: bool = True) -> None:
    self.button_events = []
    if not self.tron:  # non-TRON Ford: stock main press already turns cruise off
      return
    self.main_pressed = bool(cp.vl["Steering_Data_FD1"]["CcButtnOnOffPress"])  # driver holding cruise main button (0x083)
    self.cc_stat = int(cp.vl["EngBrakeData"]["CcStat_D_Actl"])  # PCM cruise state (0=Off, 3=Standby, 4/5=Active, 0x165)
    rising = self.main_pressed and not self.main_prev
    self.main_prev = self.main_pressed

    if rising and self.frames < 0 and self.mads_only and self.cc_stat == CC_STAT_STANDBY:  # main pressed from standby in MADS:
      self.frames = 0
      self.seen_active = False
    if self.frames < 0:  # not armed:
      self.cancel_acc = False
      return

    self.frames += 1
    if self.cc_stat == CC_STAT_OFF or self.frames > WINDOW_FRAMES:  # completed or timed out:
      self._disarm()
    elif self.cc_stat in CC_STAT_ACTIVE:  # PCM engaged ACC (CcStat 4 or 5):
      if self.hs2_sccm and not acc_adaptive and not self.cancel_acc:  # Normal Cruise on HS2-SCCM cannot cancel via 0x3E0:
        self._disarm()
      else:
        self.seen_active = True
        ret.cruiseState.enabled = False  # hide the truck's engage while Off (0x083) or camera cancel (0x3E0) runs
        self.cancel_acc = self.hs2_sccm and not self.main_pressed  # on HS2-SCCM, cancel via 0x3E0 once main is let go
    elif (self.hs2_sccm and self.seen_active) or self.frames >= REFUSED_FRAMES:
      # HS2-SCCM cancel returned PCM to standby (3), or the truck refused (slow/braking): turn MADS off with LKAS event
      if self.mads_only:
        self.button_events = [structs.CarState.ButtonEvent(pressed=True, type=ButtonType.lkas),
                              structs.CarState.ButtonEvent(pressed=False, type=ButtonType.lkas)]
      self._disarm()
    else:  # still waiting in standby before REFUSED_FRAMES:
      self.cancel_acc = False

  def update_controller(self, CC, CC_SP, CS, packer, CAN, frame: int) -> list[CanData]:
    if not self.tron:  # non-TRON Ford: nothing to send
      return []
    self.mads_only = bool(CC_SP.mads.enabled) and not CC.enabled  # remember whether next frame starts in MADS-only
    if self.hs2_sccm:  # HS2-SCCM: 0x083 CcButtnOffPress never reaches PCM; CarController.tron_acc_cancel sends 0x3E0
      return []
    # press Off once the driver has let go of main, while the truck still reads its engage
    if self.frames < 0 or self.cc_stat not in CC_STAT_ACTIVE or self.main_pressed:
      return []
    if frame % CarControllerParams.BUTTONS_STEP != 0:
      return []
    stock = {**CS.buttons_stock_values, "CcButtnOffPress": 1}
    return [fordcan.create_button_msg(packer, CAN.camera, stock),
            fordcan.create_button_msg(packer, CAN.main, stock)]
