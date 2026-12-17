"""Hooks for the eGPU icon's onroad frame cases (ui_frames_child.py)."""


def set_telemetry(opts: dict, msg) -> None:
  """A chestnut's reading, for a case whose state ui_state is made to hold (hold_state)."""
  if opts.get("chestnut_state"):
    nut = msg("chestnutState")
    nut.powerDrawW, nut.gpuUsagePercent, nut.tempC = 142, 64, 71


def count_icon_draws(calls) -> None:
  from openpilot.selfdrive.ui.bp.mici.onroad.egpu_watts_icon import EgpuWattsIcon
  render = EgpuWattsIcon._render

  def counted(self, rect):
    render(self, rect)
    if self._alpha_filter.x >= 1e-2:  # _render runs every frame and draws nothing while the icon is faded out
      calls["egpu icon drawn"] += 1
  EgpuWattsIcon._render = counted  # counts the calls


def hold_state(ui_state, name: str | None) -> None:
  """ui_state works the chestnut state out from a model and files that a synthetic case lacks: hold `name`."""
  from openpilot.selfdrive.ui.ui_state import ChestnutState
  if name:
    ui_state._update_chestnut_state = lambda: setattr(ui_state, "chestnut_state", ChestnutState[name])
  else:
    ui_state.__dict__.pop("_update_chestnut_state", None)


def jetlink_host(phase: str | None, status):
  """A JetLink host on the port in `phase` (no chestnut), `status` being the case file's synthetic status(). Returns
  the call that puts the real link back."""
  from openpilot.bluepilot import jetlink_adapter as ja
  real = (ja.status, ja.usb_speed, ja.link_on)
  if phase:
    ja.status = lambda *a: status(phase, **({"active_model": None} if phase == "failed" else {}))
    ja.usb_speed = lambda: "high-speed" if phase == "failed" else "super-speed"  # ty: ignore[invalid-assignment]  # a synthetic link
    ja.link_on = lambda: True  # ty: ignore[invalid-assignment]  # the setting on
  return lambda: (setattr(ja, "status", real[0]), setattr(ja, "usb_speed", real[1]), setattr(ja, "link_on", real[2]))
