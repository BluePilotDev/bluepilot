"""Read wlan0 power save from the kernel. AGNOS on the 3X and four ships without iw."""
import socket
import struct

# Linux gen_netlink.h and nl80211.h. The nl80211 family number is assigned at runtime.
NETLINK_GENERIC = 16
GENL_ID_CTRL = 16
CTRL_CMD_GETFAMILY = 3
CTRL_CMD_NEWFAMILY = 1
CTRL_ATTR_FAMILY_ID = 1
CTRL_ATTR_FAMILY_NAME = 2
NL80211_CMD_GET_POWER_SAVE = 62
NL80211_ATTR_IFINDEX = 3
NL80211_ATTR_PS_STATE = 93
NLM_F_REQUEST = 1

# nlmsghdr followed by genlmsghdr, then 4-byte aligned attributes in native byte order.
_HEADER = struct.Struct("=IHHIIBBH")
_ATTR = struct.Struct("=HH")


def _read(sock: socket.socket, seq: int, family: int, command: int, key: int, value: bytes, reply: int, field: int) -> bytes:
  size = _ATTR.size + len(value)
  attr = _ATTR.pack(size, key) + value + bytes(-size % 4)
  header = _HEADER.pack(_HEADER.size + len(attr), family, NLM_F_REQUEST, seq, 0, command, 1, 0)
  sock.sendto(header + attr, (0, 0))
  data, sender = sock.recvfrom(65536)
  length, kind, _, number, _, cmd, _, _ = _HEADER.unpack_from(data)
  if sender[0] != 0 or length != len(data) or kind != family or number != seq or cmd != reply:
    raise ValueError("Unexpected netlink response")

  offset = _HEADER.size
  while offset < length:
    size, key = _ATTR.unpack_from(data, offset)
    if size < _ATTR.size or offset + size > length:
      raise ValueError("Invalid netlink attribute")
    if key == field:
      return data[offset + _ATTR.size:offset + size]
    offset += (size + 3) & ~3
  raise ValueError("Missing netlink attribute")


def power_save() -> bool | None:
  """Report the measured state, or unknown when the adapter or driver cannot answer."""
  netlink = getattr(socket, "AF_NETLINK", None)
  if netlink is None:
    return None
  try:
    index = socket.if_nametoindex("wlan0")
    with socket.socket(netlink, socket.SOCK_RAW, NETLINK_GENERIC) as sock:
      sock.settimeout(.2)
      sock.bind((0, 0))
      family_id = _read(sock, 1, GENL_ID_CTRL, CTRL_CMD_GETFAMILY, CTRL_ATTR_FAMILY_NAME, b"nl80211\0", CTRL_CMD_NEWFAMILY, CTRL_ATTR_FAMILY_ID)
      family, = struct.unpack("=H", family_id)
      if family <= GENL_ID_CTRL:
        return None
      state = _read(sock, 2, family, NL80211_CMD_GET_POWER_SAVE, NL80211_ATTR_IFINDEX, struct.pack("=I", index),
                    NL80211_CMD_GET_POWER_SAVE, NL80211_ATTR_PS_STATE)
      return {0: False, 1: True}.get(struct.unpack("=I", state)[0])
  except (OSError, ValueError, struct.error):
    return None
