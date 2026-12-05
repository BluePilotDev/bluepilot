#!/usr/bin/env bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

# BluePilot: set boot and logo images (non-interactive, safe to call repeatedly)
"$DIR/scripts/boot_logo.sh" --headless --update --force --quiet

function agnos_init {
  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta
  rm -f /data/scons_cache/config.lock

  # set success flag for current boot slot
  sudo abctl --set_success

  # Check if AGNOS update is required
  if [ "$(< /VERSION)" != "$AGNOS_VERSION" ]; then
    AGNOS_PY="$DIR/openpilot/common/hardware/comma/agnos.py"
    MANIFEST="$DIR/openpilot/system/hardware/comma/agnos.json"
    if "$AGNOS_PY" --verify "$MANIFEST"; then
      sudo reboot
    fi
    while true; do
      "$DIR/openpilot/common/hardware/comma/updater" "$AGNOS_PY" "$MANIFEST"
    done
  fi
}

# BluePilot: put the GPU links back on the Adreno drivers, where AGNOS ships them
function fix_egl_adreno {
  # AGNOS's image points libEGL.so.1 and libGLESv2.so.2 at libEGL_adreno.so and libGLESv2_adreno.so, set after its
  # last ldconfig (agnos-builder's Dockerfile.agnos). The old fix_egl_adreno (removed in e29028205, #265) pointed
  # them at libEGL.so.1.0.0 and libGLESv2.so.2.0.0, and any later ldconfig does the same: a device left like that has
  # no EGL display, so every raylib window fails, the UI's included ("GPU is not ready to load data", then "Failed to
  # get EGL display" and the UI process dies). Re-point a link only when it doesn't already resolve to the Adreno
  # file, and only when AGNOS has both Adreno files, so a correct image is never touched. magic.service isn't
  # restarted (#265): the UI starts after this and loads the repaired links, and magic loads them at the next boot.
  local lib=/usr/lib/aarch64-linux-gnu
  local pair link driver
  local -a repairs=()
  for pair in libEGL.so.1:libEGL_adreno.so libGLESv2.so.2:libGLESv2_adreno.so; do
    link="${pair%%:*}"
    driver="${pair#*:}"
    [ -f "$lib/$driver" ] || return 0
    if [ "$(readlink -f "$lib/$link")" != "$(readlink -f "$lib/$driver")" ]; then
      repairs+=("$pair")
    fi
  done
  [ "${#repairs[@]}" -eq 0 ] && return 0

  echo "EGL: re-pointing ${repairs[*]%%:*} at the Adreno drivers"
  # each step is checked, and / goes back to read-only if it was before, whatever the links did
  local was_rw=0 failed=0
  [[ ",$(findmnt -no OPTIONS / 2>/dev/null)," == *,rw,* ]] && was_rw=1
  if [ "$was_rw" -eq 0 ] && ! sudo mount -o remount,rw /; then
    echo "EGL: repair failed: / could not be remounted read-write" >&2
    return 1
  fi
  for pair in "${repairs[@]}"; do
    sudo ln -sf "${pair#*:}" "$lib/${pair%%:*}" || failed=1
  done
  if [ "$was_rw" -eq 0 ] && ! sudo mount -o remount,ro /; then
    echo "EGL: / could not be remounted read-only" >&2
    failed=1
  fi
  for pair in "${repairs[@]}"; do
    if [ "$(readlink -f "$lib/${pair%%:*}")" != "$(readlink -f "$lib/${pair#*:}")" ]; then
      echo "EGL: repair failed: ${pair%%:*} does not reach ${pair#*:}" >&2
      failed=1
    fi
  done
  return "$failed"
}
# End BluePilot

function launch {
  # Remove orphaned git lock if it exists on boot
  [ -f "$DIR/.git/index.lock" ] && rm -f "$DIR/.git/index.lock"

  # Check to see if there's a valid overlay-based update available. Conditions
  # are as follows:
  #
  # 1. The DIR init file has to exist, with a newer modtime than anything in
  #    the DIR Git repo. This checks for local development work or the user
  #    switching branches/forks, which should not be overwritten.
  # 2. The FINALIZED consistent file has to exist, indicating there's an update
  #    that completed successfully and synced to disk.

  if [ -f "${DIR}/.overlay_init" ]; then
    find "${DIR}/.git" -newer "${DIR}/.overlay_init" | grep -q '.' 2> /dev/null
    if [ $? -eq 0 ]; then
      echo "${DIR} has been modified, skipping overlay update installation"
    else
      if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
        if [ ! -d /data/safe_staging/old_openpilot ]; then
          echo "Valid overlay update found, installing"
          LAUNCHER_LOCATION="${BASH_SOURCE[0]}"

          mv "$DIR" /data/safe_staging/old_openpilot
          mv "${STAGING_ROOT}/finalized" "$DIR"
          cd "$DIR"
          # releases before the openpilot/ move can't swap AGNOS on newer AGNOS, use ours
          [ ! -L system/hardware/tici/agnos.json ] && /data/safe_staging/old_openpilot/openpilot/common/hardware/comma/agnos.py --verify system/hardware/tici/agnos.json && sudo reboot

          echo "Restarting launch script ${LAUNCHER_LOCATION}"
          unset AGNOS_VERSION
          exec "${LAUNCHER_LOCATION}"
        else
          echo "openpilot backup found, not updating"
          # TODO: restore backup? This means the updater didn't start after swapping
        fi
      fi
    fi
  fi

  # handle pythonpath
  ln -sfn "$(pwd)" /data/pythonpath
  export PYTHONPATH="$PWD"

  # submodule package symlinks for PYTHONPATH imports on device.
  # on PC these come from editable installs via pyproject.toml / uv.
  ln -sfn msgq_repo/msgq msgq
  ln -sfn opendbc_repo/opendbc opendbc
  ln -sfn rednose_repo/rednose rednose
  ln -sfn teleoprtc_repo/teleoprtc teleoprtc
  ln -sfn tinygrad_repo/tinygrad tinygrad

  # BluePilot: JetLink (jetlink_repo), and with the link on, cut the comma's draw from the USB-C port from boot
  # (its owner, jetlinkd, starts ~20 s later): the comma runs from the car harness, never the host's port.
  # "off" is a missing, empty or 0 JetlinkLink, and then the root script is never run
  ln -sfn jetlink_repo/jetlink jetlink
  if [ -f /AGNOS ] && [ -f jetlink/comma/jetlink-root.sh ] && [ -s /data/params/d/JetlinkLink ] && \
     [ "$(cat /data/params/d/JetlinkLink)" != "0" ]; then
    sudo -n bash jetlink/comma/jetlink-root.sh boot /data/params/d/JetlinkLink &
  fi
  # End BluePilot

  # BluePilot: fill the nested bluepilot_lateral submodule if the installer's
  # non-recursive clone left it empty (see openpilot/sunnypilot/bluepilot_ensure_submodules.sh)
  bash openpilot/sunnypilot/bluepilot_ensure_submodules.sh || true
  # End BluePilot

  # hardware specific init
  if [ -f /AGNOS ]; then
    agnos_init
    # BluePilot: before manager starts the UI (see fix_egl_adreno). A failed repair is said; the UI may then not start
    fix_egl_adreno || echo "EGL: the GPU links are still wrong; the UI may fail with 'Failed to get EGL display'" >&2
    # End BluePilot
  fi

  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1000 > /tmp/launch_log

  # start manager
  cd openpilot/system/manager
  if [ ! -f "$DIR/prebuilt" ]; then
    # BluePilot: verbose build UI (progress + live scons line + failure log). Falls back to the
    # stock build if bp_build.py can't start, so a UI bug can't leave the device unable to build.
    ./bp_build.py || ./build.py
  fi
  ./manager.py

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
