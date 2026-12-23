"""Update Database: the published database for this build, downloaded only while parked, checked against its SHA-256
and by the lateral library, and kept only when the library would use it. The network and the library are faked; the
last class runs the real library and skips on a build whose library has no downloaded database."""
import hashlib
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from openpilot.bluepilot.system import database_update as du

FILE = "v1/16.json"
BODY = b'{"rows": "new"}\n'


def sha_line(body: bytes, name: str = "16.json") -> bytes:
  return f"{hashlib.sha256(body).hexdigest()}  {name}\n".encode()


class FakeParams:
  def __init__(self, offroad=True):
    self.offroad = offroad

  def get_bool(self, key):
    assert key == "IsOffroad"
    return self.offroad


class Response:
  def __init__(self, body: bytes, status: int = 200):
    self.body, self.status_code = body, status

  def raise_for_status(self):
    if self.status_code >= 400:
      raise OSError(f"HTTP {self.status_code}")

  def iter_content(self, chunk_size):
    for i in range(0, len(self.body), chunk_size):
      yield self.body[i:i + chunk_size]


class FakeServer:
  """requests.get for the two published files: the database and its SHA-256."""
  def __init__(self, body=BODY, sha=None, error=None):
    self.files = {du.URL + FILE: body, du.URL + FILE + ".sha256": sha_line(body) if sha is None else sha}
    self.error = error
    self.asked: list[str] = []

  def __call__(self, url, timeout, stream):
    self.asked.append(url)
    assert timeout > 0 and stream
    if self.error is not None:
      raise self.error
    return Response(self.files[url]) if url in self.files else Response(b"", 404)


def fake_library(source="downloaded", reason="", date="2026-12-20T23:30:00-05:00", commit="0123456789abcdef0123456789abcdef01234567"):
  """The library's core/database.py as the module uses it."""
  def read_database(path):
    Path(path).read_bytes()  # the file is there to be read when it is checked
    return SimpleNamespace(source=source, reason=reason, date=date, commit=commit)
  return SimpleNamespace(file_name=lambda: FILE, read_database=read_database, DOWNLOADED="downloaded",
                         NOT_NEWER="the downloaded database is not newer than the built-in one")


class UpdateCase(unittest.TestCase):
  def setUp(self):
    self.dir = tempfile.TemporaryDirectory()
    self.addCleanup(self.dir.cleanup)
    self.path = Path(self.dir.name) / "bluepilot" / "database.json"

  def update(self, server, library=None, offroad=True):
    with mock.patch.object(du, "_library", return_value=fake_library() if library is None else library):
      return du.update(FakeParams(offroad), get=server, path=self.path)

  def keep(self, body: bytes):
    self.path.parent.mkdir(parents=True, exist_ok=True)
    self.path.write_bytes(body)


class TestUpdate(UpdateCase):
  def test_refused_while_driving_without_a_download(self):
    server = FakeServer()
    status, message = self.update(server, offroad=False)
    self.assertEqual(status, du.FAILED)
    self.assertIn("park", message.lower())
    self.assertEqual(server.asked, [])
    self.assertFalse(self.path.exists())

  def test_a_newer_database_is_kept_and_its_date_told(self):
    status, message = self.update(FakeServer())
    self.assertEqual(status, du.UPDATED)
    self.assertIn("2026-12-20", message)
    self.assertEqual(self.path.read_bytes(), BODY)
    self.assertEqual(list(self.path.parent.iterdir()), [self.path])  # no temporary file left behind

  def test_the_file_kept_is_already_the_published_one(self):
    self.keep(BODY)
    server = FakeServer()
    self.assertEqual(self.update(server)[0], du.UP_TO_DATE)
    self.assertEqual(server.asked, [du.URL + FILE + ".sha256"])  # only the checksum is downloaded

  def test_the_build_already_has_it(self):
    status, _ = self.update(FakeServer(), fake_library(source="built-in", reason=fake_library().NOT_NEWER))
    self.assertEqual(status, du.UP_TO_DATE)
    self.assertFalse(self.path.exists())


class TestAFailureKeepsTheDatabaseInPlace(UpdateCase):
  OLD = b'{"rows": "old"}\n'

  def setUp(self):
    super().setUp()
    self.keep(self.OLD)

  def assertFailed(self, result, said: str):
    status, message = result
    self.assertEqual(status, du.FAILED)
    self.assertIn(said, message)
    self.assertEqual(self.path.read_bytes(), self.OLD)
    self.assertEqual(list(self.path.parent.iterdir()), [self.path])

  def test_no_internet(self):
    self.assertFailed(self.update(FakeServer(error=ConnectionError("no route"))), "no internet")

  def test_not_published_for_this_build(self):
    server = FakeServer()
    server.files.clear()
    self.assertFailed(self.update(server), "no internet")

  def test_a_download_that_does_not_match_its_checksum(self):
    self.assertFailed(self.update(FakeServer(sha=sha_line(b"something else"))), "checksum")

  def test_a_checksum_file_that_is_not_one(self):
    self.assertFailed(self.update(FakeServer(sha=b"<html>rate limited</html>")), "checksum")

  def test_a_file_too_big_to_be_the_database(self):
    body = b"x" * (du.MAX_BYTES + 1)
    self.assertFailed(self.update(FakeServer(body=body)), "too big")

  def test_a_file_the_library_refuses(self):
    library = fake_library(source="built-in", reason="the downloaded database is for format 2 with 17 bounds, not 1 with 16")
    self.assertFailed(self.update(FakeServer(), library), "format 2")

  def test_a_build_that_cannot_read_a_downloaded_database(self):
    with mock.patch.object(du, "_library", return_value=None):
      self.assertFailed(du.update(FakeParams(), get=FakeServer(), path=self.path), "can't use")


class TestDay(unittest.TestCase):
  def test_the_day_of_a_commit_date_in_its_own_offset(self):
    self.assertEqual(du.day("2026-12-20T23:30:00-05:00"), "2026-12-20")
    self.assertEqual(du.day("2026-12-21T01:15:00+09:30"), "2026-12-21")

  def test_text_that_is_not_a_date_is_given_back(self):
    self.assertEqual(du.day("soon"), "soon")


class TestPathForCarInit(UpdateCase):
  def test_the_path_only_when_a_database_is_kept(self):
    with mock.patch.object(du, "PATH", self.path):
      self.assertEqual(du.kept_path(), "")
      self.keep(BODY)
      self.assertEqual(du.kept_path(), str(self.path))

  def test_kept_outside_the_install_folder(self):
    self.assertFalse(str(du.PATH).startswith("/data/openpilot"))

  def test_car_init_is_given_the_database_kept(self):
    from openpilot.common.params import Params
    from openpilot.sunnypilot.selfdrive.car.interfaces import initialize_params
    with mock.patch.object(du, "PATH", self.path):
      self.assertNotIn("FordDatabasePath", {k for d in initialize_params(Params()) for k in d})
      self.keep(BODY)
      self.assertIn({"FordDatabasePath": str(self.path)}, initialize_params(Params()))


def _real_library():
  try:
    from opendbc.bluepilot_lateral.core import database
    return database
  except ImportError:
    return None


@unittest.skipIf(_real_library() is None, "this build's lateral library has no downloaded database (bluepilot-lateral#68)")
class TestWithTheLibrary(UpdateCase):
  """The library's own export, published and downloaded: a database newer than the build is kept, the build's own
  database is already up to date."""
  def published(self, earlier: list[str], rows=None) -> FakeServer:
    database = _real_library()
    out = Path(self.dir.name) / "published"
    database.export(out, "0123456789abcdef0123456789abcdef01234567", "2026-12-20T23:30:00-05:00", earlier,
                    database.BUILT_IN_DATABASE.rows if rows is None else rows)
    name = database.file_name()
    server = FakeServer()
    server.files = {du.URL + name: (out / name).read_bytes(), du.URL + name + ".sha256": (out / (name + ".sha256")).read_bytes()}
    return server

  def test_newer_than_the_build(self):
    database = _real_library()
    # the build's own database published first, then another: newer than the build
    server = self.published(["0" * 64, database.BUILT_IN_DATABASE.hash], database.BUILT_IN_DATABASE.rows[:-1])
    status, message = du.update(FakeParams(), get=server, path=self.path)
    self.assertEqual(status, du.UPDATED, message)
    self.assertEqual(database.read_database(self.path).source, database.DOWNLOADED)

  def test_the_build_has_it(self):
    status, message = du.update(FakeParams(), get=self.published([]), path=self.path)
    self.assertEqual(status, du.UP_TO_DATE, message)
    self.assertFalse(self.path.exists())


if __name__ == "__main__":
  unittest.main()
