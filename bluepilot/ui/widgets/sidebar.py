"""
BluePilot Sidebar Component for Raylib UI
Port of Qt SidebarBP with network card, metric cards, fan animation, and buttons

State Management:
- Uses ui_state.sm for deviceState, pandaStates (already subscribed in main loop)
- Manages BluePilot-specific params locally (SunnyLink, overlays, etc.)
- Updates metrics at a reduced rate for performance
"""

import subprocess
import threading
import time
import raylib_nb as rl
from collections.abc import Callable
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.ui.ui_state import ui_state, ChestnutState
from openpilot.selfdrive.ui.sunnypilot.layouts.sidebar import SidebarSP
from openpilot.common.hardware import PC
from openpilot.selfdrive.ui.bp.lib.bp_icon import BP_ICON
from openpilot.selfdrive.ui.bp.lib import live_delay_indicator as live_delay
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.bluepilot.system.bluetooth import links
from bluepilot.ui.lib.colors import BPColors
from bluepilot.ui.lib.constants import BPConstants, get_carrier_name
from bluepilot.ui.widgets.metric_card import MetricCard, MetricData
from bluepilot.ui.widgets.network_card import NetworkCard
from bluepilot.ui.widgets.icon_button import IconButton, InfoButton, FanWidget
from bluepilot.ui.widgets.recent_changes import show_recent_changes


ThermalStatus = log.DeviceState.ThermalStatus
NetworkType = log.DeviceState.NetworkType

NETWORK_TYPES = {
  NetworkType.none: "Offline",
  NetworkType.wifi: "WiFi",
  NetworkType.cell2G: "2G",
  NetworkType.cell3G: "3G",
  NetworkType.cell4G: "LTE",
  NetworkType.cell5G: "5G",
  NetworkType.ethernet: "Ethernet",
}


def active_ssid(nmcli_terse: str) -> str:
  """The SSID on the line marked active in `nmcli -t -f active,ssid dev wifi list` output, or "". Terse mode escapes
  ':' and '\\' in values with a backslash."""
  for line in nmcli_terse.splitlines():
    active, sep, ssid = line.partition(":")
    if sep and active == "yes" and ssid:
      return ssid.replace("\\:", ":").replace("\\\\", "\\")
  return ""


# Update intervals (in frames at 20Hz UI rate)
METRICS_UPDATE_INTERVAL = 20  # ~1 second
PARAMS_UPDATE_INTERVAL = 40   # ~2 seconds
# whether the Big Model shortcut shows: a chestnut, or JetLink on or a host on its port, looked at once a second
BIG_MODEL_CHECK_S = 1.0

# Under the fan: an icon for each way a paired phone is connected to the comma right now (bluetooth/links.py), read
# once a second. The row is centered under the fan and clears the network card to its left.
LINK_CHECK_S = 1.0
LINK_ICONS = {
  links.BLUETOOTH: "../../../bluepilot/assets/offroad/icon_link_bluetooth.png",
  links.WIFI: "../../../bluepilot/assets/offroad/icon_link_wifi.png",
  links.TAILSCALE: "../../../bluepilot/assets/offroad/icon_link_tailscale.png",
}
LINK_ICON_SIZE = 40
LINK_ICON_GAP = 8
LINK_ROW_TOP = 135  # below the fan's top: the fan (90), its percentage (5 + 28) and a gap


class SidebarBP(Widget):
  """
  BluePilot sidebar with:
  - Network card with carrier/SSID and signal bars
  - CPU, GPU, Memory metric cards (compact layout)
  - Vehicle, Connect, SunnyLink metric cards (standard layout)
  - Animated fan icon, which opens the fan slider, with an icon under it for each link a paired phone is connected over
    (Bluetooth, Wi-Fi, Tailscale)
  - Settings, Flag/Home, Info, BluePilot, Companion and Big Model settings shortcuts, Debug buttons
  """

  def __init__(self):
    super().__init__()
    self.params = Params()
    self._is_visible = True  # For compatibility with main.py

    # Network state
    self._net_type = "Offline"
    self._net_carrier_ssid = "No Connection"
    self._net_strength = 0

    # WiFi SSID background fetch
    self._wifi_ssid_cache = ""
    self._wifi_ssid_last_fetch = 0.0
    self._wifi_ssid_fetching = False

    # Metric values
    self._cpu_usage = "0%"
    self._cpu_temp = "N/A"
    self._gpu_usage = "0%"
    self._gpu_temp = "N/A"
    self._memory_usage = "0%"
    self._fan_demand = "0%"

    # Status values
    self._panda_status = ("VEHICLE", "ONLINE", BPColors.GOOD)
    self._connect_status = ("CONNECT", "OFFLINE", BPColors.WARNING)
    self._sunnylink_status = ("SUNNYLINK", "DISABLED", BPColors.DISABLED)

    # Recording state
    self._recording_audio = False

    # Callbacks
    self._on_settings_click: Callable | None = None
    self._on_flag_click: Callable | None = None
    self._on_info_click: Callable | None = None
    self._on_debug_click: Callable | None = None
    self._on_bluepilot_click: Callable | None = None
    self._on_big_model_click: Callable | None = None
    self._on_companion_click: Callable | None = None
    self._on_network_click: Callable | None = None
    self._open_settings_callback: Callable | None = None  # For compatibility

    # Create child widgets
    self._network_card = NetworkCard()
    self._network_card.set_on_click(self._handle_network_click)

    # Metric cards (compact)
    self._cpu_card = MetricCard(compact=True)
    self._gpu_card = MetricCard(compact=True)
    self._memory_card = MetricCard(compact=True)

    # Metric cards (standard)
    self._vehicle_card = MetricCard(compact=False)
    self._connect_card = MetricCard(compact=False)
    self._sunnylink_card = MetricCard(compact=False)

    # Buttons
    self._settings_btn = IconButton("../../../bluepilot/assets/offroad/icon_settings.png")
    self._settings_btn.set_on_click(self._handle_settings_click)
    self._settings_btn.set_scale(0.55)

    self._flag_btn = IconButton("../../../bluepilot/assets/offroad/icon_flag.png")
    self._flag_btn.set_on_click(self._handle_flag_click)
    self._flag_btn.set_scale(0.45)

    self._info_btn = InfoButton()
    self._info_btn.set_on_click(self._handle_info_click)

    self._debug_btn = IconButton("../../../bluepilot/assets/offroad/icon_debug.png")
    self._debug_btn.set_on_click(self._handle_debug_click)
    self._debug_btn.set_scale(0.65)

    # Shortcut straight to the BluePilot settings panel: the BP lettermark, as on its settings nav entry
    self._bluepilot_btn = IconButton(BP_ICON)
    self._bluepilot_btn.set_on_click(self._handle_bluepilot_click)
    self._bluepilot_btn.set_scale(0.65)

    # Shortcut to the Companion panel, above the BluePilot one: a phone with link arcs, as in its settings nav entry
    self._companion_btn = IconButton("../../../bluepilot/assets/offroad/icon_companion.png")
    self._companion_btn.set_on_click(self._handle_companion_click)
    self._companion_btn.set_scale(0.65)

    # Shortcut to the Big Model panel (JetLink, chestnut), above the Companion one: a GPU card, as in its settings nav
    # entry. The card is wide and short, so it is drawn larger than the square icons to match their weight
    self._big_model_btn = IconButton("../../../bluepilot/assets/offroad/icon_big_model.png")
    self._big_model_btn.set_on_click(self._handle_big_model_click)
    self._big_model_btn.set_scale(0.7)
    self._big_model_shown = False
    self._big_model_at = -float('inf')

    # Fan widget - rotates continuously based on fan speed; a tap opens the fan slider (its least speed)
    self._fan_widget = FanWidget()
    self._fan_widget.set_click_callback(self._handle_fan_click)

    # The links paired phones are connected over now, in LINK_ICONS order
    self._links: tuple[str, ...] = ()
    self._links_at = -float('inf')
    self._link_textures: dict[str, rl.Texture] = {}

    # Steering delay not calculated yet: offroad, under the fan and any link icons
    self._delay_status = live_delay.SavedDelayStatus()

    # BluePilot: sunnypilot's chestnut icons and state rules, used rather than inherited
    # (SidebarSP sets its own _sunnylink_status, which this class keeps as a tuple)
    self._chestnut = SidebarSP()

    # State tracking - frame counters for throttled updates
    self._metrics_counter = 0
    self._params_counter = 0
    self._last_update = 0

    # Layout rects (calculated in _update_layout_rects)
    self._network_rect = rl.Rectangle(0, 0, 0, 0)
    self._card_rects = []
    self._button_rects = {}

  @property
  def is_visible(self):
    """Compatibility property for main.py"""
    return self._is_visible

  def set_visible(self, visible: bool):  # ty: ignore[incompatible-method-override]  # main.py passes only a bool
    """Compatibility method for main.py"""
    self._is_visible = visible
    if visible:
      self.show_event()
    else:
      self.hide_event()

  def set_callbacks(self, on_settings: Callable | None = None, on_flag: Callable | None = None,
                    on_info: Callable | None = None, on_debug: Callable | None = None,
                    on_network: Callable | None = None, open_settings: Callable | None = None,
                    on_bluepilot: Callable | None = None, on_big_model: Callable | None = None,
                    on_companion: Callable | None = None):
    """Set button callbacks - supports both old and new API"""
    self._on_settings_click = on_settings
    self._on_flag_click = on_flag
    self._on_info_click = on_info
    self._on_debug_click = on_debug
    self._on_network_click = on_network
    self._on_bluepilot_click = on_bluepilot
    self._on_big_model_click = on_big_model
    self._on_companion_click = on_companion
    self._open_settings_callback = open_settings

  def _handle_settings_click(self):
    if self._on_settings_click:
      self._on_settings_click()
    elif self._open_settings_callback:
      self._open_settings_callback()

  def _handle_flag_click(self):
    if self._on_flag_click:
      self._on_flag_click()

  def _handle_info_click(self):
    if self._on_info_click:
      self._on_info_click()
    else:
      show_recent_changes()

  def _handle_debug_click(self):
    if self._on_debug_click:
      self._on_debug_click()

  def _handle_bluepilot_click(self):
    if self._on_bluepilot_click:
      self._on_bluepilot_click()

  def _handle_companion_click(self):
    if self._on_companion_click:
      self._on_companion_click()

  def _handle_big_model_click(self):
    if self._on_big_model_click:
      self._on_big_model_click()

  @staticmethod
  def _handle_fan_click():
    from openpilot.selfdrive.ui.bp.widgets.fan_control_tici import open_fan_control
    open_fan_control()

  def _handle_network_click(self):
    if self._on_network_click:
      self._on_network_click()
    elif self._open_settings_callback:
      # Open network settings if callback available
      self._open_settings_callback()

  def _update_state(self):
    """Update state from ui_state.sm (SubMaster) and local params"""
    sm = ui_state.sm

    # Only update on deviceState changes for most metrics
    if sm.updated.get('deviceState'):
      device_state = sm['deviceState']

      self._update_network_status(device_state)
      self._update_connection_status(device_state)
      self._update_performance_metrics(device_state)
      # the fan every message (2 Hz), not with the slower metrics, so a change from its slider shows at once
      self._fan_demand = f"{device_state.fanSpeedPercentDesired:.0f}%"
      self._fan_widget.set_fan_speed(int(device_state.fanSpeedPercentDesired))

      # Update widget states
      self._network_card.update_network(self._net_type, self._net_carrier_ssid, self._net_strength)

    # Update panda status on pandaStates changes
    if sm.updated.get('pandaStates'):
      self._update_panda_status()

    # Update params-based state at reduced rate (SunnyLink, etc.)
    self._params_counter += 1
    if self._params_counter >= PARAMS_UPDATE_INTERVAL:
      self._params_counter = 0
      self._update_sunnylink_status()

    now = time.monotonic()
    if now - self._big_model_at >= BIG_MODEL_CHECK_S:
      self._big_model_at = now
      self._big_model_shown = self._big_model_in_play()

    if now - self._links_at >= LINK_CHECK_S:
      self._links_at = now
      self._links = self._active_links()

    # Update metric cards with current values
    self._update_metric_cards()

  @staticmethod
  def _big_model_in_play() -> bool:
    """Is there a big model to show: a chestnut on the port, or JetLink on, a host on its port or JetLink unable to run
    (jetlink_status.big_model_in_play, which the comma four's home shortcut reads too)? JetLink's status is a few file
    reads, so this runs once a second, not per frame."""
    try:
      from openpilot.selfdrive.ui.bp.lib import jetlink_status
    except Exception:
      return ui_state.chestnut_state != ChestnutState.DISCONNECTED
    return jetlink_status.big_model_in_play(ui_state.chestnut_state)

  @staticmethod
  def _active_links() -> tuple[str, ...]:
    """The links a paired phone is connected over now, in LINK_ICONS order. A read of one small file in /dev/shm."""
    try:
      active = {link["via"] for link in links.read()}
    except Exception:
      return ()
    return tuple(via for via in LINK_ICONS if via in active)

  @staticmethod
  def _link_rects(vias: tuple[str, ...], fan: rl.Rectangle) -> list[rl.Rectangle]:
    """One square for each link, in a row centered under the fan."""
    width = len(vias) * LINK_ICON_SIZE + max(0, len(vias) - 1) * LINK_ICON_GAP
    x = fan.x + fan.width / 2 - width / 2
    y = fan.y + LINK_ROW_TOP
    return [rl.Rectangle(x + i * (LINK_ICON_SIZE + LINK_ICON_GAP), y, LINK_ICON_SIZE, LINK_ICON_SIZE) for i in range(len(vias))]

  def _draw_links(self, fan: rl.Rectangle) -> None:
    for via, box in zip(self._links, self._link_rects(self._links, fan), strict=True):
      texture = self._link_textures.get(via)
      if texture is None:
        texture = self._link_textures[via] = gui_app.texture(LINK_ICONS[via], LINK_ICON_SIZE, LINK_ICON_SIZE)
      rl.draw_texture_ex(texture, rl.Vector2(box.x, box.y), 0.0, LINK_ICON_SIZE / max(texture.width, 1), BPColors.WHITE)

  def _draw_live_delay(self, fan: rl.Rectangle) -> None:
    width, height = live_delay.icon_size(48)
    y = fan.y + LINK_ROW_TOP + (LINK_ICON_SIZE + LINK_ICON_GAP if self._links else 0)
    rl.draw_texture_v(gui_app.texture(live_delay.ICON, width, height), rl.Vector2(fan.x + (fan.width - width) / 2, y), BPColors.WHITE)

  def _update_network_status(self, device_state):
    """Update network type and strength"""
    try:
      self._net_type = NETWORK_TYPES.get(device_state.networkType.raw, "Unknown")
      strength = device_state.networkStrength
      self._net_strength = max(0, min(5, strength.raw + 1)) if strength > 0 else 0

      # Get carrier/SSID
      net_type = device_state.networkType
      if net_type == NetworkType.wifi:
        ssid = self._get_wifi_ssid()
        self._net_carrier_ssid = ssid if ssid else "WiFi Connected"
      elif net_type in (NetworkType.cell2G, NetworkType.cell3G, NetworkType.cell4G, NetworkType.cell5G):
        # Get carrier name from network info (cellular modem data)
        try:
          if hasattr(device_state, 'networkInfo') and device_state.networkInfo:
            operator_code = getattr(device_state.networkInfo, 'operator', None)
            if operator_code:
              self._net_carrier_ssid = get_carrier_name(str(operator_code))
            else:
              self._net_carrier_ssid = self._net_type
          else:
            self._net_carrier_ssid = self._net_type
        except Exception:
          self._net_carrier_ssid = self._net_type
      elif net_type == NetworkType.ethernet:
        self._net_carrier_ssid = "Ethernet"
      else:
        self._net_carrier_ssid = "No Connection"
    except Exception:
      self._net_type = "Offline"
      self._net_carrier_ssid = "No Connection"
      self._net_strength = 0

  def _get_wifi_ssid(self):
    """Get WiFi SSID with periodic background refresh (every 10s)"""
    now = time.monotonic()
    if now - self._wifi_ssid_last_fetch > 10.0 and not self._wifi_ssid_fetching:
      self._wifi_ssid_last_fetch = now
      self._wifi_ssid_fetching = True
      threading.Thread(target=self._fetch_wifi_ssid, daemon=True).start()
    return self._wifi_ssid_cache

  def _fetch_wifi_ssid(self):
    """Background fetch of the connected WiFi SSID from NetworkManager (AGNOS 20.6 dropped iwgetid)."""
    if PC:
      self._wifi_ssid_fetching = False
      return
    try:
      out = subprocess.check_output(["nmcli", "-t", "-f", "active,ssid", "dev", "wifi", "list", "--rescan", "no"],
                                    encoding='utf-8', timeout=3)
      self._wifi_ssid_cache = active_ssid(out)
    except Exception:
      pass
    finally:
      self._wifi_ssid_fetching = False

  def _update_connection_status(self, device_state):
    """Update Athena connection status"""
    try:
      last_ping = device_state.lastAthenaPingTime
      if last_ping == 0:
        self._connect_status = ("CONNECT", "OFFLINE", BPColors.WARNING)
      elif time.monotonic_ns() - last_ping < 80_000_000_000:  # 80 seconds
        self._connect_status = ("CONNECT", "ONLINE", BPColors.GOOD)
      else:
        self._connect_status = ("CONNECT", "ERROR", BPColors.DANGER)
    except Exception:
      self._connect_status = ("CONNECT", "OFFLINE", BPColors.WARNING)

  def _update_panda_status(self):
    """Update vehicle/panda connection status"""
    try:
      if ui_state.panda_type == log.PandaState.PandaType.unknown:
        self._panda_status = ("VEHICLE", "OFFLINE", BPColors.DANGER)
      else:
        self._panda_status = ("VEHICLE", "ONLINE", BPColors.GOOD)
    except Exception:
      self._panda_status = ("VEHICLE", "OFFLINE", BPColors.DANGER)

  def _update_performance_metrics(self, device_state):
    """Update CPU, GPU, Memory metrics at reduced rate"""
    self._metrics_counter += 1
    if self._metrics_counter < METRICS_UPDATE_INTERVAL:
      return
    self._metrics_counter = 0

    try:
      # CPU
      max_temp = device_state.maxTempC
      if -50.0 <= max_temp <= 150.0:
        self._cpu_temp = f"{max_temp:.1f}\u00b0C"
      else:
        self._cpu_temp = "N/A"

      cpu_usages = device_state.cpuUsagePercent
      if cpu_usages:
        avg_cpu = sum(cpu_usages) / len(cpu_usages)
        self._cpu_usage = f"{avg_cpu:.0f}%"
      else:
        self._cpu_usage = "0%"

      # GPU
      gpu_temps = device_state.gpuTempC
      if gpu_temps:
        self._gpu_temp = f"{gpu_temps[0]:.1f}\u00b0C"
      else:
        self._gpu_temp = "N/A"

      gpu_usage = device_state.gpuUsagePercent
      self._gpu_usage = f"{gpu_usage:.0f}%"

      # Memory
      mem_usage = device_state.memoryUsagePercent
      self._memory_usage = f"{mem_usage:.0f}%"
    except Exception:
      # Gracefully handle missing data
      pass

  def _update_sunnylink_status(self):
    """Update SunnyLink status"""
    try:
      sunnylink_enabled = self.params.get_bool("SunnylinkEnabled")
      last_ping_str = self.params.get("LastSunnylinkPingTime") or "0"
      last_ping = int(last_ping_str) if last_ping_str else 0

      if not sunnylink_enabled:
        self._sunnylink_status = ("SUNNYLINK", "DISABLED", BPColors.DISABLED)
      elif last_ping == 0:
        # Check if dongle ID exists
        dongle_id = self.params.get("SunnylinkDongleId")
        if dongle_id:
          self._sunnylink_status = ("SUNNYLINK", "OFFLINE", BPColors.WARNING)
        else:
          self._sunnylink_status = ("SUNNYLINK", "REGISTERING", BPColors.PROGRESS)
      else:
        elapsed = time.monotonic_ns() - last_ping
        if elapsed < 80_000_000_000:
          self._sunnylink_status = ("SUNNYLINK", "ONLINE", BPColors.GOOD)
        else:
          self._sunnylink_status = ("SUNNYLINK", "ERROR", BPColors.DANGER)
    except Exception:
      self._sunnylink_status = ("SUNNYLINK", "DISABLED", BPColors.DISABLED)

  def _update_metric_cards(self):
    """Update metric card data"""
    # CPU card
    cpu_color = BPColors.GOOD
    try:
      temp_val = float(self._cpu_temp.replace("\u00b0C", ""))
      if temp_val > 80:
        cpu_color = BPColors.DANGER
      elif temp_val > 70:
        cpu_color = BPColors.WARNING
    except ValueError:
      pass
    self._cpu_card.set_data(MetricData("CPU", "", self._cpu_usage, self._cpu_temp, cpu_color))

    # GPU card
    gpu_color = BPColors.GOOD
    try:
      temp_val = float(self._gpu_temp.replace("\u00b0C", ""))
      if temp_val > 75:
        gpu_color = BPColors.DANGER
      elif temp_val > 65:
        gpu_color = BPColors.WARNING
    except ValueError:
      pass
    self._gpu_card.set_data(MetricData("GPU", "", self._gpu_usage, self._gpu_temp, gpu_color))

    # Memory card
    mem_color = BPColors.GOOD
    try:
      mem_val = float(self._memory_usage.replace("%", ""))
      if mem_val > 85:
        mem_color = BPColors.DANGER
      elif mem_val > 70:
        mem_color = BPColors.WARNING
    except ValueError:
      pass
    self._memory_card.set_data(MetricData("MEMORY", "", self._memory_usage, "", mem_color))

    # Vehicle card
    self._vehicle_card.set_data(MetricData(
      self._panda_status[0], self._panda_status[1], "", "", self._panda_status[2]
    ))

    # Connect card
    self._connect_card.set_data(MetricData(
      self._connect_status[0], self._connect_status[1], "", "", self._connect_status[2]
    ))

    # SunnyLink card
    self._sunnylink_card.set_data(MetricData(
      self._sunnylink_status[0], self._sunnylink_status[1], "", "", self._sunnylink_status[2]
    ))

  def _update_layout_rects(self):
    """Calculate all layout rectangles"""
    rect = self._rect
    card_x = BPConstants.CARD_MARGIN
    card_width = BPConstants.CARD_WIDTH

    # Network card
    self._network_rect = rl.Rectangle(
      rect.x + card_x,
      rect.y + BPConstants.NETWORK_CARD_Y,
      card_width,
      BPConstants.NETWORK_CARD_HEIGHT
    )

    # Metric cards - calculate Y positions
    start_y = rect.y + BPConstants.NETWORK_CARD_Y + BPConstants.NETWORK_CARD_HEIGHT + BPConstants.CARD_SPACING

    self._card_rects = []
    y = start_y

    # Compact cards: CPU, GPU, Memory
    for _ in range(3):
      self._card_rects.append(rl.Rectangle(
        rect.x + card_x, y, card_width, BPConstants.METRIC_CARD_COMPACT_HEIGHT
      ))
      y += BPConstants.METRIC_CARD_COMPACT_HEIGHT + BPConstants.CARD_SPACING

    # Standard cards: Vehicle, Connect, SunnyLink
    for _ in range(3):
      self._card_rects.append(rl.Rectangle(
        rect.x + card_x, y, card_width, BPConstants.METRIC_CARD_STANDARD_HEIGHT
      ))
      y += BPConstants.METRIC_CARD_STANDARD_HEIGHT + BPConstants.CARD_SPACING

    # Button column constants (right side)
    btn_size = BPConstants.BUTTON_SIZE
    btn_margin = BPConstants.BUTTON_MARGIN
    self._btn_x = rect.x + rect.width - btn_size - btn_margin

    # Fan at top
    self._button_rects['fan'] = rl.Rectangle(self._btn_x, rect.y + 10, BPConstants.FAN_SIZE, BPConstants.FAN_SIZE)

  def _render(self, rect: rl.Rectangle) -> None:
    # Update layout rects if needed
    if self._rect.width != rect.width or self._rect.height != rect.height:
      self._rect = rect
      self._update_layout_rects()

    # Update state
    self._update_state()

    # Draw background with gradient
    self._draw_background(rect)

    # Draw network card
    self._network_card.render(self._network_rect)

    # Draw metric cards
    if len(self._card_rects) >= 6:
      self._cpu_card.render(self._card_rects[0])
      self._gpu_card.render(self._card_rects[1])
      self._memory_card.render(self._card_rects[2])
      self._vehicle_card.render(self._card_rects[3])
      self._connect_card.render(self._card_rects[4])
      self._sunnylink_card.render(self._card_rects[5])

    # Draw fan widget
    if 'fan' in self._button_rects:
      self._fan_widget.render(self._button_rects['fan'])
      self._draw_links(self._button_rects['fan'])
      if not ui_state.started and self._delay_status.pending():
        self._draw_live_delay(self._button_rects['fan'])

    # Draw buttons dynamically stacked from bottom up (no gaps)
    btn_size = BPConstants.BUTTON_SIZE
    btn_spacing = BPConstants.BUTTON_SPACING
    btn_margin = BPConstants.BUTTON_MARGIN
    bottom_y = self._rect.y + self._rect.height - btn_margin - btn_size

    # Settings always visible (bottom)
    self._settings_btn.render(rl.Rectangle(self._btn_x, bottom_y, btn_size, btn_size))
    bottom_y -= btn_size + btn_spacing

    # Flag only when onroad
    if ui_state.started:
      self._flag_btn.render(rl.Rectangle(self._btn_x, bottom_y, btn_size, btn_size))
      bottom_y -= btn_size + btn_spacing

    # Info always visible
    self._info_btn.render(rl.Rectangle(self._btn_x, bottom_y, btn_size, btn_size))
    bottom_y -= btn_size + btn_spacing

    # BluePilot settings shortcut, always visible, directly under the onroad debug button's slot
    if self._on_bluepilot_click is not None:
      self._bluepilot_btn.render(rl.Rectangle(self._btn_x, bottom_y, btn_size, btn_size))
      bottom_y -= btn_size + btn_spacing

    # Companion shortcut, always visible, directly above the BluePilot one
    if self._on_companion_click is not None:
      self._companion_btn.render(rl.Rectangle(self._btn_x, bottom_y, btn_size, btn_size))
      bottom_y -= btn_size + btn_spacing

    # Big Model shortcut, directly above the Companion one, while a chestnut or a JetLink host is in play
    if self._on_big_model_click is not None and self._big_model_shown:
      self._big_model_btn.render(rl.Rectangle(self._btn_x, bottom_y, btn_size, btn_size))
      bottom_y -= btn_size + btn_spacing

    # Debug only when onroad
    if ui_state.started and self._debug_btn:
      self._debug_btn.render(rl.Rectangle(self._btn_x, bottom_y, btn_size, btn_size))
      bottom_y -= btn_size + btn_spacing

    # BluePilot: chestnut status above the buttons while one is connected; display only
    if ui_state.chestnut_state != ChestnutState.DISCONNECTED:
      icon, _, opacity = self._chestnut._get_home_icon(self._chestnut._chestnut_default_img)
      scale = btn_size / icon.width
      pos = rl.Vector2(self._btn_x, bottom_y + (btn_size - icon.height * scale) / 2)
      rl.draw_texture_ex(icon, pos, 0.0, scale, rl.Color(255, 255, 255, int(255 * opacity)))

  def _draw_background(self, rect: rl.Rectangle):
    """Draw sidebar background with gradient"""
    # Main background
    rl.draw_rectangle_rec(rect, BPColors.BACKGROUND)

    # Subtle gradient effect on right side
    gradient_start = int(rect.x + rect.width * 0.7)
    gradient_width = int(rect.width * 0.3)

    for i in range(gradient_width):
      alpha = int(20 * (i / gradient_width))
      color = rl.Color(0, 0, 0, alpha)
      rl.draw_line(
        gradient_start + i, int(rect.y),
        gradient_start + i, int(rect.y + rect.height),
        color
      )

    # Right edge border
    rl.draw_line(
      int(rect.x + rect.width - 1), int(rect.y),
      int(rect.x + rect.width - 1), int(rect.y + rect.height),
      BPColors.with_alpha(BPColors.SHADOW, 60)
    )

  def show_event(self):
    """Called when sidebar becomes visible"""
    super().show_event()

  def hide_event(self):
    """Called when sidebar is hidden"""
    super().hide_event()
