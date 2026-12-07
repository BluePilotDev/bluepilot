"""BluePilot detection. Safe to import on any fork — returns False when not BluePilot."""
import hashlib
import importlib
import os
import subprocess
from functools import cache

NAME = "BluePilot"  # shown where sunnypilot shows its name (screensaver, #255)


@cache
def is_bluepilot() -> bool:
  return os.path.isfile(os.path.join(os.path.dirname(__file__), '..', '..', 'BPVERSION'))  # BPVERSION is at the repo root


# A private build: BluePilot checked out from the private repository (CONTRIBUTING.md "Private safety work"). Features
# still in private testing run only there: Database Tuning (ford_lateral_support.py database_tuning_on). git says which
# repository: the remote the checked-out branch tracks, or origin when no branch is checked out or it tracks none. The
# private repository is held as the SHA-256 of its URL as normalized_remote gives it, so public code doesn't name it.
PRIVATE_REPOSITORY_SHA256 = "ba50dbee5f31233319f2dc09dfebf8c49626217db972cff7931346e3169adb42"
PRIVATE_BUILD_ENV = "BP_PRIVATE_BUILD"  # "0" runs a private checkout as a public one
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', '..'))


def normalized_remote(url: str) -> str:
  """A git remote URL as host/owner/repo, in lower case: the https, ssh and scp-style (git@host:owner/repo) URLs of
  one repository give the same text, without a user, password, port, ".git" or slash at the end."""
  url = url.strip()
  if "://" in url:
    host, _, path = url.split("://", 1)[1].partition("/")
  else:  # scp-style: [user@]host:path
    host, _, path = url.partition(":")
  host = host.rsplit("@", 1)[-1].split(":", 1)[0]
  path = path.strip("/").removesuffix(".git")
  return f"{host}/{path}".lower()


def _git(*args: str) -> str:
  return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, timeout=5, check=True).stdout.strip()


def checkout_remote() -> str:
  """The URL of the remote the checked-out branch tracks, else origin's; "" when git can't say."""
  try:
    branch = _git("symbolic-ref", "--short", "-q", "HEAD")
    remote = _git("config", f"branch.{branch}.remote")
  except (OSError, subprocess.SubprocessError):  # no branch checked out, or it tracks no remote
    remote = "origin"
  try:
    return _git("remote", "get-url", remote)
  except (OSError, subprocess.SubprocessError):
    return ""


@cache
def _private_checkout() -> bool:
  """This checkout's remote is the private repository. git is asked once per process."""
  remote = checkout_remote()
  return bool(remote) and hashlib.sha256(normalized_remote(remote).encode()).hexdigest() == PRIVATE_REPOSITORY_SHA256


def is_private_build() -> bool:
  """BluePilot checked out from the private repository, and BP_PRIVATE_BUILD isn't "0" (read on every call)."""
  return is_bluepilot() and os.environ.get(PRIVATE_BUILD_ENV) != "0" and _private_checkout()


def _log_failure(message: str) -> None:
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.exception(message)
  except Exception:
    pass


class CrashReporting:
  """BluePilot crash reporting (bluepilot/system/sentry.py) as upstream files call it: `sentry.<function>(...)`.

  It can never stop the car software. A call runs only on BluePilot, once the module and its SDK have loaded, and
  never raises; if `init` fails, every later call does nothing, and so does a call in a process where reporting never
  started. Each call returns True when it ran, so a hook can fall back to upstream's code when it didn't.
  """
  def __init__(self) -> None:
    self._module = None
    self._off = False

  def _load(self):
    if self._module is None and not self._off:
      self._off = not is_bluepilot()
      if not self._off:
        try:
          self._module = importlib.import_module("openpilot.bluepilot.system.sentry")
        except Exception:
          self._off = True
          _log_failure("BluePilot crash reporting failed to load")
    return self._module

  def init(self, project: str) -> bool:
    """Starts reporting for a SentryProject, by name. False when it didn't start (e.g. on a PC): later calls then do
    nothing, as there's no active client, but the guard stays on."""
    if (module := self._load()) is None:
      return False
    try:
      return bool(module.init(module.SentryProject[project]))
    except Exception:
      self._module, self._off = None, True
      _log_failure("BluePilot crash reporting failed to start")
      return False

  def __getattr__(self, name: str):
    if name.startswith("_"):  # not a call: lets hasattr, copy and pickle probe the object normally
      raise AttributeError(name)

    def call(*args, **kwargs) -> bool:
      if (module := self._load()) is None:
        return False
      try:
        if not module.is_active():  # loaded, but reporting never started in this process
          return False
        getattr(module, name)(*args, **kwargs)
        return True
      except Exception:
        _log_failure(f"BluePilot crash reporting: {name} failed")
        return False
    return call


sentry = CrashReporting()
