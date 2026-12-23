"""The F-150 Lightning DC charge screen cases for ui_frames_child.py (a separate file keeps that one under the 120 KB limit)."""


def draw_dc_charge_screen(draw, attempt, snap=lambda name: None) -> None:
  """The F-150 Lightning DC charge screen in each state (DC_CHARGE_STATES), from the message bp_dc_charge sends: charging
  with 8 min of power history, the pins at their limit with the heater on, waiting for data, nothing read yet, and the
  CAN-only mode (no comma power)."""
  from openpilot.bluepilot.selfdrive.dc_charge.dc_charged import to_message
  from openpilot.bluepilot.selfdrive.dc_charge.session import ChargeState
  from openpilot.selfdrive.ui.bp.widgets.dc_charge_screen import Charge, DcChargeScreen

  def charging(pin: float = 48.0, heater: float = 0.0) -> ChargeState:
    state = ChargeState(0.0)
    for i in range(240):
      state.update({"dcStatus": "CHARGING", "evseType": "HIGH_LEVEL_DC", "gear": "PARK", "packVoltage": 400.0 + i * 0.1,
                    "packCurrent": -min(500.0, 40.0 + i * 4.0), "socDisplayed": 20.0 + i * 0.2, "energyKwh": 26.0 + i * 0.27,
                    "currentRequested": 500.0, "truckMaxCurrent": 500.0, "powerLimitKw": 220.0, "stationMaxCurrent": 500.0,
                    "stationMaxVoltage": 920.0, "chargerOutputPercent": 100.0, "pinTemp1": pin, "pinTemp3": pin - 2,
                    "packTempMin": 24.0, "packTempAvg": 27.0, "packTempMax": 31.0, "coolantInletTemp": 22.0, "heaterKw": heater},
                   i * 2.0)
    return state

  def can_only() -> ChargeState:
    state = ChargeState(0.0)
    for i in range(240):
      state.update({"dcStatus": "CHARGING", "packVoltage": 400.0 + i * 0.1, "packCurrent": -min(500.0, 40.0 + i * 4.0),
                    "socDisplayed": 20.0 + i * 0.2, "energyKwh": 26.0 + i * 0.27, "packTempMin": 24, "packTempMax": 31,
                    "cellMvMin": 3950.5, "cellMvMax": 3963.0, "coolantTemp": 22.5}, i * 2.0)
    return state

  obd_states = (charging(), charging(80.0, 4.2), charging())
  for state in obd_states:
    state.obd = True
  cases = {"charging": (obd_states[0], 480.0), "pins at the limit, heater on": (obd_states[1], 480.0),
           "waiting for data": (obd_states[2], 520.0), "nothing read yet": (ChargeState(0.0), 3.0),
           "CAN only, no comma power": (can_only(), 480.0)}
  for name, (state, now) in cases.items():
    def run(state=state, now=now, name=name):
      screen = DcChargeScreen(lambda: None)
      screen.charge = Charge(to_message(state, now).dcChargeBP)
      draw(screen, 3, last_frame=lambda: snap(f"dc charge {name}"))
    attempt(f"charge/{name}", run)
