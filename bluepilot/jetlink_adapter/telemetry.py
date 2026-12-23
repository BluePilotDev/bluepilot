"""
modelDataV2BP: JetLink's big model as modeld saw it, one message per model frame, for logs and route review (D2 b).

Both modelds send it beside modelDataV2SP, with the link on or off. It holds what no other message has: the big
model's state (jetlink.openpilot STATES) and the count of swaps and hand-backs, each a step change in which model
drives. Which model drove the frame is modelV2.big. Offroad progress stays in the JetlinkProgress param.

While the big model drives it also carries the host's health and the link's numbers. JetLink already has both on the
comma: the server's telemetry rides on an answer about once a second (client.last_state), the server's timings on
every answer (client.last_timings), and the big model counts its held and late frames (trips). Before this they only
reached cloudlog. Everything here is attribute reads on modeld's frame thread, and none of it may raise.
"""
import math

from openpilot.cereal import custom
import openpilot.cereal.messaging as messaging

SERVICE = "modelDataV2BP"
# the schema's states; JetLink promises one of its STATES, and a name outside the enum would raise on modeld's frame
# thread, so anything else is logged as none
STATES = frozenset(custom.ModelDataV2BP.AcceleratorState.schema.enumerants)
UINT32_MAX = 2 ** 32 - 1
UINT8_MAX = 2 ** 8 - 1

# the server's telemetry keys (TegraTelemetry.read) -> HostTelemetry's float fields
HOST_FLOATS = {'temp_c': 'tempC', 'memory_temp_c': 'memoryTempC', 'power_w': 'powerW', 'power_limit_w': 'powerLimitW'}
# and its whole-number fields, with each one's ceiling
HOST_INTS = {'supply_mv': ('supplyMv', UINT32_MAX), 'supply_ma': ('supplyMa', UINT32_MAX),
             'gpu_load_pct': ('gpuLoadPct', UINT8_MAX), 'gpu_clock_mhz': ('gpuClockMhz', UINT32_MAX),
             'fan_rpm': ('fanRpm', UINT32_MAX)}


def accelerator_state(hooks, model) -> str:
  try:
    state = hooks.state(model)
  except Exception:
    return 'none'
  return state if state in STATES else 'none'


def handovers(model) -> int:
  """The joining model's swaps and hand-backs (JoinedModel.handovers); 0 for any other model."""
  return _count(getattr(model, 'handovers', 0))


def _count(value, ceiling: int = UINT32_MAX) -> int:
  """A whole number for a UInt field: 0 for anything that is not one or is negative, clamped to the field."""
  return min(max(value, 0), ceiling) if isinstance(value, int) and not isinstance(value, bool) else 0


def _number(value) -> float | None:
  """A finite float, or None."""
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return None
  value = float(value)
  return value if math.isfinite(value) else None


def fill_host(builder, state) -> bool:
  """HostTelemetry from the server's telemetry dict; False (and nothing set) without one."""
  if not isinstance(state, dict) or not state:
    return False
  for key, field in HOST_FLOATS.items():
    if (value := _number(state.get(key))) is not None:
      setattr(builder, field, value)
  for key, (field, ceiling) in HOST_INTS.items():
    value = state.get(key)
    if isinstance(value, float) and math.isfinite(value):
      value = int(value)
    setattr(builder, field, _count(value, ceiling))
  builder.valid = True
  return True


def fill_link(builder, client, trips) -> bool:
  """LinkStats from the client's last server timings (gpu, queue, total in us) and the big model's frame counts."""
  timings = getattr(client, 'last_timings', None)
  if not isinstance(timings, tuple) or len(timings) != 3:
    return False
  numbers = [n for n in (_number(t) for t in timings) if n is not None]
  if len(numbers) != 3:
    return False
  builder.serverGpuMs, builder.serverQueueMs, builder.serverTotalMs = (max(n, 0.0) / 1e3 for n in numbers)
  builder.framesLost = _count(getattr(client, 'frames_lost', 0))
  if trips is not None:
    builder.heldFrames = _count(getattr(trips, 'held', 0))
    builder.overFrames = _count(getattr(trips, 'over', 0))
  builder.valid = True
  return True


def message(hooks, model, valid: bool = True):
  msg = messaging.new_message(SERVICE)
  msg.valid = valid
  data = msg.modelDataV2BP
  data.acceleratorState = accelerator_state(hooks, model)
  data.handovers = handovers(model)
  if data.acceleratorState == 'running':
    try:
      # the joining model's client and trips are the big model's while it drives
      client = getattr(model, 'client', None)
      if client is not None and not getattr(client, 'dead', False):
        fill_host(data.host, getattr(client, 'last_state', None))
        fill_link(data.link, client, getattr(model, 'trips', None))
    except Exception:
      pass   # health is never worth modeld's frame
  return msg
