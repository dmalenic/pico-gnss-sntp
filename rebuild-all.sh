#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
#

echo "Rebuilding Pico"
mkdir -p build_pico         # make build directory if it does not already exist
cd build_pico || exit 1     # change to build directory
rm -rf -- *                 # remove previous build artefacts if present
# prepare and build, if ether fails return to parent directory and exit
# make sure to remove intermediate artefacts that may contain WIFI_PASSWORD in clear
# shellcheck disable=SC2015
cmake -DPICO_BOARD=pico -DPICO_PLATFORM=rp2040 -DCMAKE_BUILD_TYPE=Release .. &&
  cmake --build . -j16 || { ( grep WIFI_PASSWORD -Rl . | xargs rm ) && cd .. && echo "Pico build failed" && exit 2; }
grep WIFI_PASSWORD -Rl . | xargs rm
cd ..

echo "Rebuilding Pico-W"
mkdir -p build_pico_w       # make build directory if it does not already exist
cd build_pico_w || exit 3   # change to build directory
rm -rf -- *                 # remove previous build artefacts if present
# prepare and build, if ether fails return to parent directory and exit
# make sure to remove intermediate build artefacts that may contain WIFI_PASSWORD in clear
# shellcheck disable=SC2015
cmake -DPICO_BOARD=pico_w -DPICO_PLATFORM=rp2040 -DCMAKE_BUILD_TYPE=Release .. &&
  cmake --build . -j16 || { (grep WIFI_PASSWORD -Rl . | xargs rm ) && cd .. && echo "Pico-W build failed" && exit 4; }
grep WIFI_PASSWORD -Rl . | xargs rm
cd ..

echo "Rebuilding Pico2"
mkdir -p build_pico2        # make build directory if it does not already exist
cd build_pico2 || exit 5    # change to build directory
rm -rf -- *                 # remove previous build artefacts if present
# prepare and build, if ether fails return to parent directory and exit
# make sure to remove intermediate build artefacts that may contain WIFI_PASSWORD in clear
# shellcheck disable=SC2015
cmake -DPICO_BOARD=pico2 -DPICO_PLATFORM=rp2350 -DCMAKE_BUILD_TYPE=Release .. &&
  cmake --build . -j16 || { (grep WIFI_PASSWORD -Rl . | xargs rm ) && cd .. && echo "Pico2 build failed" && exit 6; }
grep WIFI_PASSWORD -Rl . | xargs rm
cd ..

echo "Rebuilding Pico2-W"
mkdir -p build_pico2_w      # make build directory if it does not already exist
cd build_pico2_w || exit 7  # change to build directory
rm -rf -- *                 # remove previous build artefacts if present
# prepare and build, if ether fails return to parent directory and exit
# make sure to remove intermediate build artefacts that may contain WIFI_PASSWORD in clear
# shellcheck disable=SC2015
cmake -DPICO_BOARD=pico2_w -DPICO_PLATFORM=rp2350 -DCMAKE_BUILD_TYPE=Release .. &&
  cmake --build . -j16 || { ( WIFI_PASSWORD -Rl . | xargs rm ) && cd .. && echo "Pico2-W build failed" && exit 8; }
grep WIFI_PASSWORD -Rl . | xargs rm
cd ..

exit 0
