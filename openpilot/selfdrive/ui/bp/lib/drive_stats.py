"""Format the comma 3X Drive Stats card from cached comma connect data."""
from dataclasses import dataclass

from openpilot.common.constants import CV


@dataclass(frozen=True)
class StatRow:
  label: str
  values: tuple[str, str, str]  # drives, distance, hours


@dataclass(frozen=True)
class DriveStatsView:
  columns: tuple[str, str, str]
  rows: tuple[StatRow, ...]
  has_data: bool


def fmt_count(n: float) -> str:
  """1284 -> "1,284", in full up to 999,999 (the card scales its values to fit); from a million in millions ("1.2M")."""
  n = int(n)
  if n >= 1_000_000:
    return f"{n / 1_000_000:.1f}M"
  return f"{n:,}"


def drive_stats_view(stats: dict | None, metric: bool) -> DriveStatsView:
  stats = stats if isinstance(stats, dict) else {}
  columns = ("Drives", "km" if metric else "Miles", "Hours")

  def row(label: str, data) -> StatRow:
    data = data if isinstance(data, dict) else {}
    distance = float(data.get("distance", 0) or 0)
    if metric:
      distance *= CV.MPH_TO_KPH
    return StatRow(label, (fmt_count(data.get("routes", 0) or 0), fmt_count(distance),
                           fmt_count((data.get("minutes", 0) or 0) / 60)))

  if not (isinstance(stats.get("all"), dict) or isinstance(stats.get("week"), dict)):
    # nothing from comma connect yet (unregistered, or never online)
    return DriveStatsView(columns, (StatRow("Total", ("-", "-", "-")), StatRow("Week", ("-", "-", "-"))), False)
  return DriveStatsView(columns, (row("Total", stats.get("all")), row("Week", stats.get("week"))), True)
