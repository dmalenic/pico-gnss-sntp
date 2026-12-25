#!/usr/bin/env bash

echo "Building Pico"
cd build_pico || exit 1
cmake --build . -j16 || { cd .. && echo "Pico build failed" && exit 2; }
cd ..

echo "Building Pico-W"
cd build_pico_w || exit 3
cmake --build . -j16 || { cd .. && echo "Pico-W build failed" && exit 4; }
cd ..

echo "Building Pico2"
cd build_pico2 || exit 5
cmake --build . -j16 || { cd .. && echo "Pico2 build failed" && exit 6; }
cd ..

echo "Building Pico2-W"
cd build_pico2_w || exit 7
cmake --build . -j16 || { cd .. && echo "Pico2-W build failed" && exit 8; }
cd ..

exit 0
