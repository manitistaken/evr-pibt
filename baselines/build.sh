#!/bin/bash
# Fetches Lifelong LaCAM and RHCR at the commits used in the paper, applies our patches and builds both into
# baselines/build. Needs git, g++ and the Boost header files (Ubuntu: libboost-dev). About three minutes.
set -euo pipefail
cd "$(dirname "$0")"
here="$PWD"
mkdir -p build
cd build

fetch() {   # folder, address, commit, patch
    [ -d "$1" ] && { echo "$1 is already there"; return; }
    git -c core.autocrlf=false clone --quiet "$2" "$1.tmp"
    git -C "$1.tmp" -c advice.detachedHead=false checkout --quiet "$3"
    git -C "$1.tmp" -c core.autocrlf=false apply --whitespace=nowarn "$here/patches/$4"
    mv "$1.tmp" "$1"
}
fetch lacam https://github.com/allegorywrite/lllg.git ae7d1bb6f79fd4dfae6a2b7c20e332c395fe8d26 lacam.patch
git -C lacam submodule --quiet update --init third_party/argparse
fetch rhcr https://github.com/Jiaoyang-Li/RHCR.git d009a3bd716419b0d6c04aead9dbca1720c012da rhcr.patch

(cd lacam && g++ -O3 -std=c++17 -pthread -I lacam/include -I third_party/argparse/include main.cpp lacam/src/*.cpp -o main)
echo "built baselines/build/lacam/main"
(cd rhcr && for f in $(ls src/*.cpp | grep -v driver.cpp) grid_main.cpp; do echo "$f"; done |
    xargs -P "$(nproc)" -I{} sh -c 'g++ -O3 -std=c++17 -w -I inc -c {} -o $(echo {} | tr / _).o' && g++ ./*.o -o grid_main)
echo "built baselines/build/rhcr/grid_main"
