"""Fixed Comma Utility download shared by the two device menus and paired phones. Never runs the file."""
import os
import urllib.request

from openpilot.common.utils import atomic_write

URL = "https://raw.githubusercontent.com/tonesto7/op-utilities/main/CommaUtility.sh"
DESTINATION = "/data/CommaUtility.sh"
MAX_BYTES = 256 * 1024


def download(destination: str = DESTINATION) -> None:
  with urllib.request.urlopen(URL, timeout=15) as response:
    script = response.read(MAX_BYTES + 1)
    length = response.headers.get("Content-Length")
  if len(script) > MAX_BYTES or (length is not None and len(script) != int(length)):
    raise ValueError("Unexpected Comma Utility download size")
  if not script.startswith(b"#!/bin/bash\n"):
    raise ValueError("Unexpected Comma Utility script header")

  with atomic_write(destination, "wb", overwrite=True) as output:
    output.write(script)
    os.fchmod(output.fileno(), 0o755)
