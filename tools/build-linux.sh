#!/bin/sh
# Build re-nfsu natively on Linux with clang or gcc and SDL2.
#   tools/build-linux.sh [-t] [-asan] [-ubsan]
#                                        builds into .local/build-linux, binary .local/build-linux/app/nfsu; -t runs nfsu_test
#                                        -asan builds in .local/build-linux-asan with AddressSanitizer (RelWithDebInfo)
#                                        -ubsan adds UndefinedBehaviorSanitizer (combine with -asan for ASan+UBSan+LSan)
# Game data: directory from NFSU_GAME_DIR, else ~/Games/nfsu.
# anvil (shared code) comes from FetchContent at the tag in CMakeLists.txt; ANVIL_DIR=<path> uses a local checkout instead
# (FETCHCONTENT_SOURCE_DIR_ANVIL).
# Requirements: cmake (3.20 or newer), a C++17 compiler, SDL2 and OpenGL development headers (for example
# libsdl2-dev and libgl1-mesa-dev on Debian/Ubuntu).
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
run_tests=0
asan=0
ubsan=0
for opt in "$@"; do
  case "$opt" in
    -t) run_tests=1 ;;
    -asan) asan=1 ;;
    -ubsan) ubsan=1 ;;
    *) echo "unknown option $opt" >&2; exit 2 ;;
  esac
done

if [ "$asan" = 1 ] || [ "$ubsan" = 1 ]; then
  if [ "$asan" = 1 ]; then build="$root/.local/build-linux-asan"; else build="$root/.local/build-linux-ubsan"; fi
  sanitize=""
  if [ "$asan" = 1 ]; then
    sanitize="-fsanitize=address -fno-omit-frame-pointer -D__SANITIZE_ADDRESS__=1"
  fi
  if [ "$ubsan" = 1 ]; then
    sanitize="${sanitize:+$sanitize }-fsanitize=undefined -fno-sanitize-recover=undefined"
  fi
  cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    "-DCMAKE_C_FLAGS=$sanitize" "-DCMAKE_CXX_FLAGS=$sanitize" \
    ${ANVIL_DIR:+"-DFETCHCONTENT_SOURCE_DIR_ANVIL=$ANVIL_DIR"}
else
  build="$root/.local/build-linux"
  cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=Release \
    ${ANVIL_DIR:+"-DFETCHCONTENT_SOURCE_DIR_ANVIL=$ANVIL_DIR"}
fi
# A bare --parallel is an unlimited "make -j" with Makefiles.
cmake --build "$build" --parallel "$(nproc)"
if [ "$run_tests" = 1 ]; then
  game=${NFSU_GAME_DIR:-$HOME/Games/nfsu}
  if [ "$asan" = 1 ] && [ -f "$root/tools/lsan.supp" ] && [ "$(uname -s)" != Darwin ]; then
    export LSAN_OPTIONS="${LSAN_OPTIONS:+$LSAN_OPTIONS:}suppressions=$root/tools/lsan.supp"
  fi
  if [ "$ubsan" = 1 ]; then
    export UBSAN_OPTIONS="${UBSAN_OPTIONS:+$UBSAN_OPTIONS:}halt_on_error=1:print_stacktrace=1"
  fi
  # No sound, memory limit for test runs: tests run without a window in the foreground.
  SDL_AUDIODRIVER=dummy NFSU_BACKGROUND=1 NFSU_TEST_MEM_MB=${NFSU_TEST_MEM_MB:-4096} "$build/tests/nfsu_test" "$game"
fi
