"""BluePilot: the brake status on the onroad screen. Red only means the brake lights are on, never regen."""

BRAKE_LIGHT_RGB = (255, 60, 60)


def brake_lights_on(sm, started_frame: int) -> bool:
  """From a live, valid carStateBP of this drive. Its source (opendbc carstate_ext.py) is the lamp status and, with
  openpilot longitudinal, the stock camera's ACCDATA brake requests."""
  if not (sm.alive["carStateBP"] and sm.valid["carStateBP"]) or sm.recv_frame["carStateBP"] < started_frame:
    return False
  status = sm["carStateBP"].brakeLightStatus
  return status.dataAvailable and status.brakeLightsOn
