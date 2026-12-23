"""Parse dated route names."""
from datetime import datetime


def parse_route_datetime(route_base):
    """Return the recording's local timestamp, when encoded in the route name."""
    try:
        parts = route_base.split('--')
        if len(parts) < 2:
            return None
        year, month, day = map(int, parts[0].split('-'))
        if not 2000 <= year <= 2100:
            return None
        time_components = parts[1].split('-')
        hour = int(time_components[0])
        minute = int(time_components[1]) if len(time_components) > 1 else 0
        second = int(time_components[2]) if len(time_components) > 2 else 0
        return datetime(year, month, day, hour, minute, second)
    except (ValueError, TypeError):
        return None
