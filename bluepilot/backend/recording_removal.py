"""Review and remove the exact copies of one parked recording."""
from dataclasses import dataclass
import os
from pathlib import Path
import shutil

from bluepilot.backend.companion import ROUTE
from bluepilot.backend.recording_storage import DIRECTORY_FLAGS, RecordingCopy, recording_copy, scan_recording_source, volume_identity
from bluepilot.system.recording_cleanup import recording_change_lock


class RecordingChanged(ValueError):
    pass


@dataclass(frozen=True)
class ReviewedVolume:
    path: Path
    identity: tuple[int, int]
    copies: tuple[RecordingCopy, ...]


@dataclass(frozen=True)
class RemovalReview:
    route: str
    external: tuple[int, int] | None
    volumes: tuple[ReviewedVolume, ...]


@dataclass(frozen=True)
class RemovalResult:
    removed: int
    reviewed: int


def _scan_volumes(internal, external, route, check):
    volumes = []
    for source in (internal, external):
        if source is None:
            continue
        path = Path(source)
        check()
        identity, copies, incomplete = scan_recording_source(path, route, check)
        if incomplete:
            raise RecordingChanged("Some recording copies could not be verified")
        if any(volume.identity == identity for volume in volumes):
            raise RecordingChanged("Recording storage changed")
        volumes.append(ReviewedVolume(path, identity, copies))
    return tuple(volumes)


def prepare_removal(internal, external, route, expected, check, *, opened_external_volume):
    if not expected or ROUTE.fullmatch(f"{route}--0") is None:
        raise ValueError("Open a recording before reviewing removal")
    with recording_change_lock(blocking=False):
        check()
        if volume_identity(external) != opened_external_volume:
            raise RecordingChanged("Reopen the drive after changing external storage")
        volumes = _scan_volumes(internal, external, route, check)
        copies = [copy for volume in volumes for copy in volume.copies]
        if {copy.number for copy in copies} != expected or volume_identity(external) != opened_external_volume:
            raise RecordingChanged("Recording storage changed. Reopen the drive and review it again")
        if any(copy.locked or not copy.regular_files_only for copy in copies):
            raise RecordingChanged("The drive has clips in use or files that cannot be verified")
        return RemovalReview(route, opened_external_volume, volumes)


def remove_reviewed_recording(internal, external_root, review, check):
    """Recheck an already approved review before removing any files."""
    with recording_change_lock(blocking=False):
        check()
        external = external_root()
        if volume_identity(external) != review.external or _scan_volumes(internal, external, review.route, check) != review.volumes:
            raise RecordingChanged("Recording storage changed. Review the drive again")
        removed = 0
        total = sum(len(volume.copies) for volume in review.volumes)
        started = False
        try:
            for volume in review.volumes:
                if not volume.copies:
                    continue
                directory = os.open(volume.path, DIRECTORY_FLAGS)
                try:
                    mounted = os.fstat(directory)
                    if (mounted.st_dev, mounted.st_ino) != volume.identity:
                        raise RecordingChanged("Recording volume changed during removal")
                    for copy in volume.copies:
                        check()
                        if volume_identity(external_root()) != review.external or volume_identity(volume.path) != volume.identity:
                            raise RecordingChanged("Recording volume changed during removal")
                        if copy.locked or not copy.regular_files_only or recording_copy(directory, copy.name, copy.number) != copy:
                            raise RecordingChanged("Recording segment changed during removal")
                        started = True
                        shutil.rmtree(copy.name, dir_fd=directory)
                        removed += 1
                finally:
                    os.close(directory)
        except (OSError, RecordingChanged):
            if not started:
                raise
        return RemovalResult(removed, total)
