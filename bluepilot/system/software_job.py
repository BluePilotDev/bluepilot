"""Run the same fixed utilities as the Software panel, under the checkout owner's account."""
import sys

from bluepilot.system import comma_utility, github_key


def run(action: str) -> bool:
  if action == "test":
    return github_key.check_github()
  if action == "restore":
    github_key.restore()
    return github_key.check_github()
  jobs = {"utility": comma_utility.download, "backup": github_key.backup, "keep": github_key.keep}
  jobs[action]()
  return True


if __name__ == "__main__":
  sys.exit(0 if run(sys.argv[1]) else 2)
