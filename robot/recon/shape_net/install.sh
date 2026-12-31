#!/usr/bin/env bash
# The environment of the second network (SAM 3D Objects), from nothing: install.sh <folder> [--check]
#
# Makes <folder>/env (Python 3.12, about 10 GB) and <folder>/sam-3d-objects out of lock.txt beside this script: every package at
# its version and with its hash, every source at its commit. It fetches packages and code, never weights: README.md says which
# files belong where. Started again it goes on where it stopped. --check changes nothing and exits 0 only when all of it holds.
#
# Needs python3.12 with venv, git, gcc and g++, and a CUDA 12.8 toolkit with nvcc in $CUDA_HOME (for building; not to run).
# JOBS: how many files are compiled at once (8). PIP_CACHE_DIR: a pip cache to use (default: none is kept).
set -euo pipefail
export LC_ALL=C.UTF-8
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
stop() { echo "install.sh: $*" >&2; exit 1; }
say() { echo "$(date +%T) $*"; }
[ $# -ge 1 ] && [ $# -le 2 ] && [ "${1#-}" = "$1" ] && [ "${2:---check}" = "--check" ] || { echo "usage: install.sh <folder> [--check]" >&2; exit 2; }
command -v python3.12 > /dev/null || stop "no python3.12 on this machine"
check() { PYTHONDONTWRITEBYTECODE=1 python3.12 -I "$here/check.py" "$@"; }     # outside the environment: runs nothing of it

if [ "${2:-}" = "--check" ]; then
    folder=$(cd "$1" 2> /dev/null && pwd) && [ -x "$folder/env/bin/python" ] || stop "no environment in $1"
    rc=0; warp=$(mktemp -d)
    check files "$folder" || rc=1
    (cd "$folder" && LIDRA_SKIP_INIT=1 HF_HUB_OFFLINE=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 WARP_CACHE_PATH="$warp" \
        PYTHONPATH="$folder/sam-3d-objects" "$folder/env/bin/python" -W ignore "$here/check.py" works) || rc=1
    find "$warp" -delete
    [ $rc = 0 ] && echo "all of it holds" || echo "NOT in order"
    exit $rc
fi

toolkit=${CUDA_HOME:-}
[ -x "$toolkit/bin/nvcc" ] || stop "no CUDA toolkit: set CUDA_HOME to one of version 12.8 that has bin/nvcc"
"$toolkit/bin/nvcc" --version | grep -q "release 12\.8" || stop "the toolkit in $toolkit is not CUDA 12.8"
for tool in git gcc g++; do command -v $tool > /dev/null || stop "no $tool on this machine"; done
python3.12 -c "import ensurepip, venv" 2> /dev/null || stop "python3.12 cannot make environments (Ubuntu: the package python3.12-venv)"
mkdir -p "$1"; folder=$(cd "$1" && pwd); build=$folder/build; log=$build/install.log
if [ ! -e "$folder/env" ]; then
    free=$(df -BG --output=avail "$folder" | tail -1 | tr -dc 0-9)
    [ "$free" -ge 15 ] || stop "$free GB free in $folder, 15 are needed (and 13 more for the weights)"
fi
mkdir -p "$build/tmp"
export TMPDIR=$build/tmp PIP_CONFIG_FILE=/dev/null PIP_DISABLE_PIP_VERSION_CHECK=1 PYTHONNOUSERSITE=1
[ -n "${PIP_CACHE_DIR:-}" ] || export PIP_NO_CACHE_DIR=1
py=$folder/env/bin/python; site=$folder/env/lib/python3.12/site-packages
[ -x "$py" ] && "$py" -m pip --version > /dev/null 2>&1 || { say "environment"; python3.12 -m venv "$folder/env"; }
run() { echo "== $*" >> "$log"; "$@" >> "$log" 2>&1 || { tail -15 "$log" >&2; stop "$step failed; everything it said is in $log"; }; }

fetch() {   # fetch <address> <commit> <folder>
    [ "$(git -C "$3/." rev-parse --show-toplevel 2> /dev/null)" = "$3" ] || run git init -q "$3"
    [ "$(git -C "$3" rev-parse -q --verify HEAD 2> /dev/null)" = "$2" ] && return
    run git -C "$3" fetch -q --depth 1 "$1" "$2"
    run git -C "$3" checkout -q --detach "$2"
}

compiler() {    # a copy of the toolkit in the layout cumm's build looks for, with the one header it lacks
    export CUDA_HOME=$build/cuda PATH=$folder/env/bin:$build/cuda/bin:$PATH LD_LIBRARY_PATH=$build/cuda/lib MAX_JOBS=${JOBS:-8}
    [ -e "$build/cuda/ready" ] && return
    run mkdir -p "$build/cuda"
    run cp -r "$toolkit/." "$build/cuda/"
    run mkdir -p "$build/cuda/targets/x86_64-linux"
    run ln -sfn ../../include "$build/cuda/targets/x86_64-linux/include"
    run ln -sfn ../../lib "$build/cuda/targets/x86_64-linux/lib"
    run cp "$site/nvidia/cuda_nvrtc/include/nvrtc.h" "$build/cuda/include/"
    run ln -sfn "$site/nvidia/cuda_nvrtc/lib/libnvrtc.so.12" "$build/cuda/lib/libnvrtc.so"
    touch "$build/cuda/ready"
}

pip() { run nice -n 10 "$py" -m pip install --no-deps --force-reinstall "$@"; }      # forced: one that was cut off counts as there
check todo "$folder" > "$build/todo.txt"
total=$(wc -l < "$build/todo.txt"); n=0
while read -r kind name version pin address part <&3; do
    n=$((n + 1)); step="$name $version"; say "$n/$total $step"
    case $kind in
        wheel) pip --require-hashes --only-binary :all: "$name @ $address#${pin/:/=}" ;;
        index)  # nobody wrote down this wheel's hash: its files are compared before it is installed
            mkdir -p "$build/wheels"; find "$build/wheels" -type f -delete
            run "$py" -m pip download --no-deps --only-binary :all: --index-url "$address" -d "$build/wheels" "$name==$version"
            check wheel "$build"/wheels/*.whl "$name" || stop "$step is not the package it was"
            pip --no-index "$build"/wheels/*.whl; find "$build/wheels" -type f -delete ;;
        build)
            compiler
            fetch "$address" "$pin" "$build/$name"
            # spconv's build imports itself: an installed copy would be taken for the source
            [ "$name" != spconv-cu128 ] || run "$py" -m pip uninstall -y spconv spconv-cu128
            how=()                              # only the network's own path is needed: what it uses of these two runs without CUDA
            [ "$name" != gsplat ] || how=(BUILD_NO_CUDA=1)
            [ "$name" != pytorch3d ] || how=(PYTORCH3D_FORCE_NO_CUDA=1)
            [ "$name" != spconv-cu128 ] || how=(CUMM_CUDA_VERSION=12.8 CUMM_CUDA_ARCH_LIST=12.0 CUMM_DISABLE_JIT=1 SPCONV_DISABLE_JIT=1)
            run env "${how[@]}" PIP_NO_INDEX=1 nice -n 10 "$py" -m pip install --no-deps --no-build-isolation -v "$build/$name/$part" ;;
        *) stop "lock.txt has a line it cannot read: $kind $name" ;;
    esac
done 3< "$build/todo.txt"
while read -r _ name commit address <&3; do
    step=$name; say "$name at ${commit:0:7}"; fetch "$address" "$commit" "$folder/$name"
done 3< <(grep '^code ' "$here/lock.txt")
left=$(check todo "$folder") && [ -z "$left" ] || stop "still missing: $left"
say "installed. Now put the weights in their places (README.md), then: install.sh $1 --check. $build can be deleted."
