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
