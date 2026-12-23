#!/usr/bin/env bash
# Build the original upstream 0.8.1 release with only official PR #338.
# No sudo, apt, pip or modification of the Qbo workspace.
set -euo pipefail

HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" != "--isolated" ]]; then
  exec env -i HOME="$HOME" USER="${USER:-qbo}" PATH=/usr/bin:/bin LANG=C.UTF-8 \
    bash --noprofile --norc "$HERE/build_overlay.sh" --isolated
fi
# Keep Git output non-interactive even with TERM removed by env -i.
export GIT_PAGER=cat
WS="$HOME/qbo_usb_cam_ws"
SRC="$WS/src/usb_cam"
REV=cb2ae6bc0a312de629f84fef933fb3e07dac1ef8
FILE=include/usb_cam/utils.hpp
PATCH="$HERE/0001-epoch-microseconds.patch"

mkdir -p "$WS/src"
if [[ ! -e "$SRC" ]]; then
  git clone --depth 1 --branch 0.8.1 https://github.com/ros-drivers/usb_cam.git "$SRC"
fi
cd "$SRC"
[[ "$(git rev-parse --show-toplevel)" == "$(pwd -P)" ]]
[[ "$(git rev-parse HEAD)" == "$REV" ]] || {
  echo "Unexpected upstream revision; refusing to alter $SRC" >&2; exit 1;
}
# Only the intended worktree change is permitted, including on retries.
git diff --cached --quiet
[[ -z "$(git ls-files --others --exclude-standard)" ]]
if git diff --quiet; then
  git apply --check "$PATCH"
  git apply "$PATCH"
fi
[[ "$(git diff --name-only)" == "$FILE" ]]
git apply --reverse --check "$PATCH"
cmp "$FILE" <(git show "HEAD:$FILE" | sed 's@epoch_time.tv_usec / 1000.0@epoch_time.tv_usec@')
git diff --check
git --no-pager diff -- "$FILE"

# Verify both the real corrected header and the timestamp conversion.
mkdir -p "$WS/checks"
g++ -std=c++17 -I "$SRC/include" "$HERE/test_epoch_shift.cpp" \
  -Wl,--wrap=gettimeofday -Wl,--wrap=clock_gettime -o "$WS/checks/test_epoch_shift"
"$WS/checks/test_epoch_shift"

# Only system Humble is sourced in this subprocess. Existing venvs are untouched.
set +u
source /opt/ros/humble/setup.bash
set -u
export COLCON_HOME="$WS/.colcon"
cd "$WS"
colcon --log-base "$WS/log" build --base-paths "$SRC" \
  --build-base "$WS/build" --install-base "$WS/install" \
  --packages-select usb_cam --allow-overriding usb_cam \
  --cmake-args -DBUILD_TESTING=OFF
echo "Overlay built: $WS/install/local_setup.bash"
echo "Activate after sourcing Qbo; verify ros2 pkg prefix usb_cam before launch."
