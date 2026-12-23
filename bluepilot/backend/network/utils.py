"""The comma's Wi-Fi address, for the Companion's shared-Wi-Fi transfers and status."""


def get_wifi_ip():
    """Get WiFi interface IP address (first wlan interface found)"""
    try:
        import netifaces
        for iface in netifaces.interfaces():
            if iface.startswith('wlan'):
                addrs = netifaces.ifaddresses(iface)
                if netifaces.AF_INET in addrs:
                    for addr in addrs[netifaces.AF_INET]:
                        ip = addr.get('addr')
                        if ip and not ip.startswith('127.'):
                            return ip
    except ImportError:
        # Fallback without netifaces
        import subprocess
        try:
            result = subprocess.run(['ip', 'addr', 'show', 'wlan0'],
                                    capture_output=True, text=True, timeout=2)
            for line in result.stdout.split('\n'):
                if 'inet ' in line:
                    ip = line.strip().split()[1].split('/')[0]
                    return ip
        except (OSError, subprocess.SubprocessError, IndexError):
            pass
    return None


def saved_wifi_networks(timeout=2.0):
    """The SSIDs of the Wi-Fi networks NetworkManager has saved, sorted, leaving out the comma's own hotspot.

    These are the networks the comma's preferred network picker offers (WifiFavoriteSSID). An empty list when
    NetworkManager can't be reached, as on a PC."""
    try:
        from jeepney import DBusAddress, new_method_call
        from jeepney.io.blocking import open_dbus_connection
        from jeepney.low_level import MessageType

        from openpilot.system.ui.lib.networkmanager import NM, NM_CONNECTION_IFACE, NM_SETTINGS_IFACE, NM_SETTINGS_PATH
    except ImportError:
        return []
    ssids = set()
    try:
        with open_dbus_connection(bus="SYSTEM") as connection:
            settings = DBusAddress(NM_SETTINGS_PATH, bus_name=NM, interface=NM_SETTINGS_IFACE)
            reply = connection.send_and_get_reply(new_method_call(settings, "ListConnections"), timeout=timeout)
            if reply.header.message_type == MessageType.error:
                return []
            for path in reply.body[0]:
                address = DBusAddress(path, bus_name=NM, interface=NM_CONNECTION_IFACE)
                reply = connection.send_and_get_reply(new_method_call(address, "GetSettings"), timeout=timeout)
                if reply.header.message_type == MessageType.error:
                    continue
                wireless = dict(reply.body[0]).get("802-11-wireless")
                if not wireless or wireless.get("mode", ("s", ""))[1] == "ap":
                    continue
                ssid = bytes(wireless.get("ssid", ("ay", b""))[1]).decode("utf-8", "replace")
                if ssid:
                    ssids.add(ssid)
    except (OSError, TimeoutError, ValueError, KeyError, TypeError, IndexError):
        return []
    return sorted(ssids, key=str.casefold)
