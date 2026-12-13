"""
BluePilot: the comma four's Models page with sunnypilot's Camera Offset and BluePilot's Steer Delay by Speed added.

sunnypilot puts CameraOffset (meters, + moves the model's center left) on the comma 3X's Models page and on
sunnylink, but not on the comma four's. Same param, range and condition as the comma 3X
(selfdrive/ui/sunnypilot/layouts/settings/models.py): shown while a model bundle is active. It moves where the model
steers: modeld_v2's CameraOffsetHelper shears the model's input transform, re-reading the param about every 3 s.

BPSpeedDelay ("Steer Delay by Speed") mirrors the comma 3X Models panel toggle on Ford vehicles: off by default,
applies on the next drive.
"""
from openpilot.bluepilot.selfdrive.modeld.speed_delay import supports_speed_delay
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl
from openpilot.selfdrive.ui.sunnypilot.mici.layouts.models import ModelsLayoutMici
from openpilot.selfdrive.ui.bp.mici.widgets.floatbutton import BigParamFloatControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr

CAMERA_OFFSET_PARAM = "CameraOffset"
CAMERA_OFFSET_RANGE = (-0.35, 0.35)  # meters, as the comma 3X's control (-35..35 cm) and sunnylink
CAMERA_OFFSET_STEP = 0.01
SPEED_DELAY_PARAM = "BPSpeedDelay"


def format_camera_offset(value: float) -> str:
  """The value as the comma 3X's description puts it: + moves the model's center left, - right."""
  if round(value, 2) == 0:
    return "0.00 m"
  return f"{abs(value):.2f} m {'left' if value > 0 else 'right'}"


class CameraOffsetControl(BigParamFloatControl):
  def _format_value(self, value: float) -> str:
    return format_camera_offset(value)


class ModelsLayoutMiciBP(ModelsLayoutMici):
  def __init__(self):
    super().__init__()
    self.speed_delay_toggle = BigParamControl(
      tr("steer delay by speed"),
      SPEED_DELAY_PARAM,
      description=tr("Use a speed-dependent steering delay on Ford vehicles (verified stock curve or " +
                     "hybrid highway-anchor fallback) in place of a single fixed or live delay. " +
                     "Takes effect on the next drive."),
    )
    self.speed_delay_toggle.set_visible(
      lambda: ui_state.CP is not None and supports_speed_delay(ui_state.CP.carFingerprint, ui_state.CP.brand)
    )
    self._scroller.add_widget(self.speed_delay_toggle)

    low, high = CAMERA_OFFSET_RANGE
    self.camera_offset = CameraOffsetControl("Camera Offset", CAMERA_OFFSET_PARAM, min=low, max=high, step=CAMERA_OFFSET_STEP)
    # the comma 3X shows it only with a model bundle active (models.py: camera_offset = active_bundle is not None)
    self.camera_offset.set_visible(lambda: ui_state.active_bundle is not None)
    self._scroller.add_widget(self.camera_offset)

  def show_event(self):
    super().show_event()
    self.speed_delay_toggle.refresh()
