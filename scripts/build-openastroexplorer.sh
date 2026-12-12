#!/usr/bin/env bash
# SPDX-License-Identifier: LGPL-2.1-or-later
# Build as the checkout owner. Only the optional /usr/local copy needs sudo.
set -euo pipefail

usage() {
    cat <<'USAGE'
Usage: scripts/build-openastroexplorer.sh [options]
  --jobs N          Parallel compile jobs (default 1 for the Radxa Zero 3)
  --build-dir DIR   Reuse a CMake build tree (default build if already configured
                    with Ninja for this checkout, otherwise build-oae)
  --test            Run the serial simulator and weather tests on the staged build
  --install         Test and switch only the OpenAstroExplorer executable link
  --prefix DIR      Install under DIR instead of /usr/local (no sudo for custom DIR)
  --help            Show this help
USAGE
}

fail() { printf 'Error: %s\n' "$*" >&2; exit 1; }

root=$(cd -- "$(dirname -- "$0")/.." && pwd -P)
build="$root/build-oae"
if [[ -f "$root/build/build.ninja" ]] &&
    grep -Fqx "CMAKE_HOME_DIRECTORY:INTERNAL=$root" "$root/build/CMakeCache.txt"; then
    build="$root/build"
fi
jobs=1
prefix=/usr/local
test_build=false
activate=false
while (($#)); do
    case "$1" in
        --jobs) jobs=${2:?Missing job count}; shift ;;
        --build-dir) build=${2:?Missing build directory}; shift ;;
        --prefix) prefix=${2:?Missing install prefix}; shift ;;
        --test) test_build=true ;;
        --install) activate=true; test_build=true ;;
        --help|-h) usage; exit 0 ;;
        *) usage >&2; fail "Unknown argument $1" ;;
    esac
    shift
done
[[ $jobs =~ ^[1-9][0-9]*$ ]] || fail "Job count must be a positive integer"
[[ $(uname -s) == Linux ]] || fail "The private bundle requires Linux"
build=$(realpath -m -- "$build")
prefix=$(realpath -m -- "$prefix")
name=indi_lx200_OnStep_OpenAstroExplorer
link="$prefix/bin/$name"
if $activate && [[ -e $link && ! -L $link ]]; then
    fail "Refusing to replace a regular file at $link"
fi

# Leave the generator, optimization flags and test dependencies of existing
# builds alone. No need to build indiserver, cameras, examples or GoogleTest.
options=(-DINDI_OAE_BUNDLE=ON -DINDI_BUILD_DRIVERS=ON -DINDI_BUILD_CLIENT=ON -DINDI_BUILD_SHARED=ON)
if [[ ! -f "$build/CMakeCache.txt" ]]; then
    # glibc's _FORTIFY_SOURCE also requires optimization in CMake's feature probes.
    options+=(-DCMAKE_BUILD_TYPE=Release -DCMAKE_TRY_COMPILE_CONFIGURATION=Release)
    if command -v ninja >/dev/null; then options+=(-G Ninja); fi
fi
cmake -S "$root" -B "$build" "${options[@]}"
cmake --build "$build" --target indi_lx200generic --parallel "$jobs"

# Stage without privileges. CMake rewrites the runpaths to $ORIGIN, removing
# build-tree paths even when the original build used absolute paths.
stage="$build/openastroexplorer"
unset DESTDIR LD_LIBRARY_PATH LD_PRELOAD
cmake --install "$build" --component OpenAstroExplorer --prefix "$stage"
mv -fT -- "$stage/indi_lx200generic" "$stage/$name"
libs=(libindidriver.so.2 libindiAlignmentDriver.so.2 libindiclient.so.2)
verify_bundle() {
    local dir=$1 deps lib
    deps=$(ldd "$dir/$name")
    if [[ $deps == *"not found"* ]]; then fail "Missing dependencies in $deps"; fi
    for lib in "${libs[@]}"; do
        [[ $deps == *"$lib => $dir/$lib "* ]] || fail "$dir/$name is not using its private $lib"
    done
}
verify_bundle "$stage"
printf 'Built and verified %s\n' "$stage/$name"

if $test_build; then
    python3 -B "$root/integs/test_openastroexplorer.py" "$stage/$name" -v
    python3 -B "$root/integs/test_oae_weather.py"
fi
if ! $activate; then exit 0; fi

priv=()
if [[ $prefix == /usr/local && $EUID != 0 ]]; then priv=(sudo); fi
releases="$prefix/lib/indi-openastroexplorer"
revision=$(git -C "$root" rev-parse --short=9 HEAD 2>/dev/null || echo local)
"${priv[@]}" mkdir -p -- "$prefix/bin" "$releases"
release=$("${priv[@]}" mktemp -d "$releases/$revision.XXXXXXXX")
"${priv[@]}" install -m 755 -- "$stage/$name" "$release/"
for lib in "${libs[@]}"; do
    "${priv[@]}" install -m 644 -- "$stage/$lib" "$release/"
done
"${priv[@]}" chmod 755 "$release"
verify_bundle "$release"
if [[ -L $link ]]; then
    printf 'Previous link target: %s\n' "$(readlink -- "$link")"
elif [[ -e $link ]]; then
    fail "Refusing to replace a regular file at $link"
fi
"${priv[@]}" ln -s -- "$release/$name" "$release/activate"
"${priv[@]}" mv -fT -- "$release/activate" "$link"
printf 'Linked %s -> %s\n' "$link" "$(readlink -- "$link")"
printf 'Restart the driver when the observing session is idle. No services were restarted.\n'
