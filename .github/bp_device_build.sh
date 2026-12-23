#!/usr/bin/env bash
# Build in the AGNOS userspace on a Linux ARM64 runner.
set -eo pipefail
source /etc/profile
set -u

test -f /AGNOS
test "$(uname -m)" = aarch64
cd /data/openpilot
cat /VERSION
clang --version | head -1

# Use the Python ABI, libraries and toolchain shipped with this AGNOS image.
export TMPDIR=/data/build-tmp
mock_deps=/data/build-tools
mkdir -p "$HOME" "$TMPDIR" "$mock_deps"
python3 -m pip install -q --no-deps --target "$mock_deps" tinymesa==25.2.7.2
export PYTHONPATH="$PWD:$PWD/msgq_repo:$PWD/opendbc_repo:$PWD/rednose_repo:$PWD/teleoprtc_repo:$PWD/tinygrad_repo:$PWD/jetlink_repo:$mock_deps"

# SCons still compiles the driving warps with SKIP_TINYGRAD_COMPILE. Its actions only inherit selected env vars.
script=openpilot/selfdrive/modeld/SConscript
mock='DEV=MOCK+QCOM HCQ_RUNTIME_DEV=CPU:LLVM:arm64,cortex-a75,fp-armv8,sha2,lse,neon,crc,aes'
sed -i "s/'DEV=QCOM /'$mock /" "$script"
grep -Fq "'$mock " "$script"
# msgq selects its device implementation by checking for /dev/ion at build time.
touch /dev/ion
SKIP_TINYGRAD_COMPILE=1 scons --minimal

for binary in openpilot/selfdrive/pandad/pandad openpilot/system/camerad/camerad openpilot/system/loggerd/loggerd; do
  test -x "$binary"
  LC_ALL=C readelf -h "$binary" | grep -E 'Machine:[[:space:]]+AArch64$'
  dependencies=$(LC_ALL=C ldd "$binary")
  if [[ "$dependencies" == *"not found"* ]]; then
    printf 'Unresolved AGNOS dependency in %s\n%s\n' "$binary" "$dependencies" >&2
    exit 1
  fi
done

# Each device uses a different camera geometry. Verify the driving and monitoring warps for both.
models=openpilot/selfdrive/modeld/models
test -s "$models/driving_tinygrad.pkl"
test -s "$models/dmonitoring_model_tinygrad.pkl"
for size in 1344x760 1928x1208; do
  test -s "$models/driving_warp_${size}_tinygrad.pkl"
  test -s "$models/dm_warp_${size}_tinygrad.pkl"
done
test -s panda/board/obj/panda_h7.bin.signed
test -s panda/board/obj/bootstub.panda_h7.bin

find . -type f \( -name '*.a' -o -name '*.o' -o -name '*.os' -o -name '*.pyc' -o -name 'moc_*' \) -delete
find . -type d -name __pycache__ -prune -exec rm -rf {} +
find . -type f \( -name SConstruct -o -name SConscript \) -delete
# The mock GPU fixtures are used in CI and include large trace recordings.
rm -rf tinygrad_repo/test/mockgpu
rm -rf .sconsign.dblite tools/release release
rm -f "$models"/*.onnx* openpilot/sunnypilot/modeld*/models/*.onnx* compile_commands.json
touch prebuilt
cp /VERSION agnos-build-version
