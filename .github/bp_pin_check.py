#!/usr/bin/env python3
"""BluePilot: fail a PR whose opendbc_repo pin isn't on BluePilotDev/opendbc bp-full, whose pinned opendbc commit points
the nested library at a commit that isn't on BluePilotDev/bluepilot-lateral main (#520), whose panda pin isn't on
BluePilotDev/bluepilot-panda bp-panda, or whose jetlink_repo pin isn't on BluePilotDev/jetlink bp-jetlink (#801).

A pin on an open PR branch can vanish when that branch is rebased or deleted, and it skips that repo's own review and
checks. GitHub's compare API answers reachability without a clone: compare/<branch>...<pin> is `behind` or `identical`
when the pin is the branch tip or one of its ancestors. Anything else, or no answer, fails.
usage: bp_pin_check.py [<merge result ref>, default HEAD]   (env: GITHUB_TOKEN, optional)"""
import json
import os
import subprocess
import sys
import urllib.request

ODBC, ODBC_BRANCH = "BluePilotDev/opendbc", "bp-full"
LIBRARY, LIBRARY_BRANCH, LIBRARY_PATH = "BluePilotDev/bluepilot-lateral", "main", "opendbc/bluepilot_lateral"
PANDA, PANDA_BRANCH = "BluePilotDev/bluepilot-panda", "bp-panda"
JETLINK, JETLINK_BRANCH = "BluePilotDev/jetlink", "bp-jetlink"
FIX = "merge the car code / library PR first, then move the pin to its merge commit"
PANDA_FIX = "merge the panda PR into bp-panda first, then move the pin to its merge commit"
JETLINK_FIX = "merge the JetLink PR into bp-jetlink first, then move the pin to its merge commit"


def api(path: str):
  """GET https://api.github.com/<path> as parsed JSON; raises on a network error or a non-2xx answer."""
  token = os.environ.get("GITHUB_TOKEN")
  headers = {"Accept": "application/vnd.github+json", **({"Authorization": f"Bearer {token}"} if token else {})}
  with urllib.request.urlopen(urllib.request.Request(f"https://api.github.com/{path}", headers=headers), timeout=30) as r:
    return json.load(r)


def check(name: str, pin: str, repo: str, branch: str, fix: str = FIX) -> str | None:
  """None when pin is reachable from repo's branch, else the failure message."""
  try:
    status = api(f"repos/{repo}/compare/{branch}...{pin}")["status"]
  except Exception as e:  # no answer, or not the answer compare gives: either way the pin isn't proven on the branch
    status = f"unknown: {e!r}"
  if status in ("behind", "identical"):
    return None
  return f"{name} pin {pin[:9]} is not on {repo} {branch} (compare status: {status}): {fix}"


def library_pin(odbc_pin: str) -> str:
  """The library commit the pinned opendbc commit points at: the contents API reports a submodule with its sha."""
  entry = api(f"repos/{ODBC}/contents/{LIBRARY_PATH}?ref={odbc_pin}")
  if entry.get("type") != "submodule":
    raise ValueError(f"{LIBRARY_PATH} is not a submodule there: {entry!r}")
  return entry["sha"]


def gitlink(ref: str, path: str) -> str:
  """The commit a submodule points at in ref's tree (`160000 commit <sha>\t<path>`)."""
  return subprocess.run(["git", "ls-tree", ref, path], check=True, capture_output=True, text=True).stdout.split()[2]


def main(argv: list[str]) -> int:
  ref = argv[0] if argv else "HEAD"
  odbc_pin = gitlink(ref, "opendbc_repo")
  results = [("opendbc_repo", "opendbc_repo", odbc_pin, ODBC, ODBC_BRANCH, check("opendbc_repo", odbc_pin, ODBC, ODBC_BRANCH))]
  try:
    lib_pin = library_pin(odbc_pin)
    results.append(("opendbc_repo", "library", lib_pin, LIBRARY, LIBRARY_BRANCH, check("library", lib_pin, LIBRARY, LIBRARY_BRANCH)))
  except Exception as e:
    results.append(("opendbc_repo", "library", "", LIBRARY, LIBRARY_BRANCH,
                    f"library pin in {ODBC} {odbc_pin[:9]} could not be read ({e!r}): {FIX}"))
  panda_pin = gitlink(ref, "panda")
  results.append(("panda", "panda", panda_pin, PANDA, PANDA_BRANCH, check("panda", panda_pin, PANDA, PANDA_BRANCH, PANDA_FIX)))
  jetlink_pin = gitlink(ref, "jetlink_repo")
  results.append(("jetlink_repo", "jetlink_repo", jetlink_pin, JETLINK, JETLINK_BRANCH,
                  check("jetlink_repo", jetlink_pin, JETLINK, JETLINK_BRANCH, JETLINK_FIX)))

  for path, name, pin, repo, branch, error in results:
    print(f"::error file={path}::{error}" if error else f"ok: {name} pin {pin[:9]} is on {repo} {branch}")
  return 1 if any(error for *_, error in results) else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
