"""Measure the physical copies of a single parked recording."""
from dataclasses import dataclass
import os
import stat

from bluepilot.backend.companion import ROUTE

DIRECTORY_FLAGS = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW


@dataclass(frozen=True)
class RecordedFile:
    name: str
    device: int
    inode: int
    mode: int
    size: int
    modified: int


@dataclass(frozen=True)
class RecordingCopy:
    name: str
    number: int
    identity: tuple[int, int, int]
    files: tuple[RecordedFile, ...]

    @property
    def bytes(self):
        return sum(file.size for file in self.files if stat.S_ISREG(file.mode))

    @property
    def locked(self):
        return any(file.name.endswith(".lock") for file in self.files)

    @property
    def regular_files_only(self):
        return all(stat.S_ISREG(file.mode) for file in self.files)


def volume_identity(root):
    if root is None:
        return None
    try:
        info = os.stat(root, follow_symlinks=False)
        return (info.st_dev, info.st_ino) if stat.S_ISDIR(info.st_mode) else None
    except OSError:
        return None


def recording_copy(directory, name, number):
    segment = os.open(name, DIRECTORY_FLAGS, dir_fd=directory)
    try:
        identity = os.fstat(segment)
        with os.scandir(segment) as entries:
            files = []
            for entry in entries:
                info = entry.stat(follow_symlinks=False)
                files.append(RecordedFile(entry.name, info.st_dev, info.st_ino, info.st_mode, info.st_size, info.st_mtime_ns))
        current = os.stat(name, dir_fd=directory, follow_symlinks=False)
        stamp = identity.st_dev, identity.st_ino, identity.st_mtime_ns
        if stamp != (current.st_dev, current.st_ino, current.st_mtime_ns):
            raise OSError("Recording segment changed during the scan")
    finally:
        os.close(segment)
    return RecordingCopy(name, number, stamp, tuple(sorted(files, key=lambda file: file.name)))


def scan_recording_source(root, route, check):
    copies = []
    incomplete = False
    directory = os.open(root, DIRECTORY_FLAGS)
    try:
        with os.scandir(directory) as entries:
            for entry in entries:
                match = ROUTE.fullmatch(entry.name)
                if match is None or match[1] != route:
                    continue
                number = int(match[2])
                if number >= 1 << 22:
                    continue
                check()
                try:
                    copies.append(recording_copy(directory, entry.name, number))
                except OSError:
                    incomplete = True
        scanned = os.fstat(directory)
        identity = scanned.st_dev, scanned.st_ino
        if identity != volume_identity(root):
            raise OSError("Recording volume changed during the scan")
    finally:
        os.close(directory)
    return identity, tuple(sorted(copies, key=lambda item: item.name)), incomplete


def review_storage(internal, external, route, expected, check, *, opened_external_volume):
    sources = []
    seen = set()
    incomplete = volume_identity(external) != opened_external_volume
    for source, root in (("internal", internal), ("external", external)):
        if root is None:
            continue
        check()
        try:
            _, copies, partial = scan_recording_source(root, route, check)
        except OSError:
            incomplete = True
            continue
        if copies:
            sources.append({"source": source, "copies": len(copies), "bytes": sum(item.bytes for item in copies),
                            "locked": sum(item.locked for item in copies)})
            seen.update(item.number for item in copies)
        incomplete |= partial
    missing = len(expected - seen)
    check()
    changed_volume = volume_identity(external) != opened_external_volume
    return {"route": route, "segments": len(seen), "missing": missing, "partial": incomplete or changed_volume or missing > 0, "sources": sources}
