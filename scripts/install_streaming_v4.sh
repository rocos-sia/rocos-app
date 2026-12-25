#!/usr/bin/env bash
# Local simulation staging. Run only against an already configured single-arm build.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
build=$(realpath "${1:-build/release}")
prefix=$(realpath -m "${2:-build/v4-single}")
test -f "$build/CMakeCache.txt"
if [[ -e "$prefix" ]]; then
    echo "Choose a new staging directory. Already exists: $prefix" >&2
    exit 1
fi
cmake --build "$build" --parallel "${JOBS:-2}" --target rocosAppMain \
    librocos streaming_mujoco_runner streaming_test streaming_replay
cmake --install "$build" --prefix "$prefix" --component v4
cmake --install "$build/librocos" --prefix "$prefix"
clients=$(mktemp -d "$build/installed-clients.XXXXXX")
cmake -S examples/streaming -B "$clients" -G Ninja -Dlibrocos_DIR="$prefix/lib/cmake/librocos" \
    -DCMAKE_PREFIX_PATH="$prefix" -DCMAKE_BUILD_TYPE=Release
cmake --build "$clients" --parallel "${JOBS:-2}"
install -m 755 "$clients"/librocos_streaming_* "$build/bin/streaming_replay" "$prefix/bin/"
mkdir -p "$prefix/share/rocos/config/robots"
cp -a config/robots/talon "$prefix/share/rocos/config/robots/"
cp -a config/scripts "$prefix/share/rocos/config/"
cp -a web "$prefix/share/rocos/"
(
    cd "$prefix"
    ldd bin/rocosAppMain >dependencies.txt
    if grep -q 'not found' dependencies.txt; then
        cat dependencies.txt >&2
        exit 1
    fi
    find bin lib include share -type f -print0 | sort -z | xargs -0 sha256sum >SHA256SUMS
)
printf 'Staged in %s\n' "$prefix"
