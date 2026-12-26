#!/bin/sh
# Baut re-nfsu nativ auf macOS (Apple Silicon) mit clang und SDL2 (docs/macos.md).
#   tools/build-mac.sh [-t] [-a] [-asan]
#                                    builds to .local/build-mac, result .local/build-mac/app/nfsu; -t runs nfsu_test
#                                    afterwards, -a packs NFSU.app and installs it to /Applications (make-app-mac.sh),
#                                    -asan builds in .local/build-mac-asan with AddressSanitizer (RelWithDebInfo)
# Spieldaten: Ordner aus der Umgebungsvariable NFSU_GAME_DIR, sonst ~/Games/nfsu.
# anvil (gemeinsamer Code) kommt per FetchContent auf dem Tag aus CMakeLists.txt; ANVIL_DIR=<pfad> nimmt stattdessen einen
# lokalen Checkout (FETCHCONTENT_SOURCE_DIR_ANVIL).
# Voraussetzung: brew install cmake sdl2 (cmake 3.20 oder neuer).
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
run_tests=0
pack_app=0
asan=0
for opt in "$@"; do
  case "$opt" in
    -t) run_tests=1 ;;
    -a) pack_app=1 ;;
    -asan) asan=1 ;;
    *) echo "unknown option $opt" >&2; exit 2 ;;
  esac
done
if [ "$asan" = 1 ] && [ "$pack_app" = 1 ]; then
  echo "-asan and -a cannot be combined" >&2
  exit 2
fi
if [ "$asan" = 1 ]; then
  build="$root/.local/build-mac-asan"
  sanitize="-fsanitize=address -fno-omit-frame-pointer -D__SANITIZE_ADDRESS__=1"
  cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_OSX_ARCHITECTURES=arm64 \
    "-DCMAKE_C_FLAGS=$sanitize" "-DCMAKE_CXX_FLAGS=$sanitize" \
    ${ANVIL_DIR:+"-DFETCHCONTENT_SOURCE_DIR_ANVIL=$ANVIL_DIR"}
else
  build="$root/.local/build-mac"
  cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_ARCHITECTURES=arm64 \
    ${ANVIL_DIR:+"-DFETCHCONTENT_SOURCE_DIR_ANVIL=$ANVIL_DIR"}
fi
cmake --build "$build" --parallel "$(sysctl -n hw.ncpu)"
if [ "$pack_app" = 1 ]; then
  sh "$root/tools/make-app-mac.sh" --install
fi
if [ "$run_tests" = 1 ]; then
  game=${NFSU_GAME_DIR:-$HOME/Games/nfsu}
  # Kein Ton, Speichergrenze für Testläufe: Tests laufen ohne Fenster im Vordergrund.
  SDL_AUDIODRIVER=dummy NFSU_BACKGROUND=1 NFSU_TEST_MEM_MB=${NFSU_TEST_MEM_MB:-4096} "$build/tests/nfsu_test" "$game"
fi
