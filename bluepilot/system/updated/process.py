"""
BluePilot: manager's updated entry, pointed at BluePilot's wrapper (updated_bp.py). Kept apart so process_config imports
nothing heavy.

The stock entry's name, should_run and enabled are kept, so upstream's choices still hold. Two changes:
- it is a RestartingPythonProcess: one that dies (or that the Software panel's Restart Updater stops) is started again,
  where upstream's PythonProcess stays dead until manager restarts;
- with DisableUpdates on it isn't started: the stock updater exits at once then, which would only restart it.
"""
from openpilot.bluepilot.system.manager.restarting_process import RestartingPythonProcess

NAME = "updated"
MODULE = "openpilot.bluepilot.system.updated.updated_bp"


def replace(procs: list) -> list:
  out = []
  for p in procs:
    if p.name == NAME:
      stock_should_run = p.should_run

      def should_run(started, params, CP, stock_should_run=stock_should_run):
        return stock_should_run(started, params, CP) and not params.get_bool("DisableUpdates")
      p = RestartingPythonProcess(NAME, MODULE, should_run, enabled=p.enabled)
    out.append(p)
  return out
