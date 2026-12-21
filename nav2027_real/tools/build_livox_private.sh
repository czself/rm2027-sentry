#!/usr/bin/env bash
# Build a navigation-only SDK. Keep the SDK's bundled spdlog and fmt symbols
# local so ROS's system spdlog cannot destroy objects with a different ABI.
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source_dir=${1:-"$HOME/Livox-SDK2"}
[[ -f "$source_dir/sdk_core/CMakeLists.txt" ]] || {
    echo "Missing Livox-SDK2 sources in $source_dir" >&2
    exit 1
}
dest="$root/install/livox_private/lib"
mkdir -p "$root/build" "$dest"
build_dir=$(mktemp -d "$root/build/livox_private.XXXXXXXX")
trap 'rm -rf -- "$build_dir"' EXIT
printf '%s\n' '{ local: *spdlog*; *3fmt*; };' > "$build_dir/logger.map"
cmake -S "$source_dir" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS="-include cstdint" \
    -DCMAKE_SHARED_LINKER_FLAGS="-Wl,--version-script=$build_dir/logger.map"
cmake --build "$build_dir" --target livox_lidar_sdk_shared --parallel 2
lib=liblivox_lidar_sdk_shared.so
sdk="$build_dir/sdk_core/$lib"
nm -D --defined-only "$sdk" > "$build_dir/exports"
grep -qw LivoxLidarSdkInit "$build_dir/exports"
if grep -Eq 'spdlog|3fmt' "$build_dir/exports"; then
    echo 'SDK still exposes private logging symbols' >&2
    exit 1
fi
install -m 0755 "$sdk" "$build_dir/$lib"
mv -f "$build_dir/$lib" "$dest/$lib"
sha256sum "$dest/$lib"
