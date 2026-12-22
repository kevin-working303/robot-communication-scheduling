#!/usr/bin/env bash
set -eu
D=${ROBOTLINK_HOME:-$HOME/.cache/robotlink-v5}
B="$D/scenario-c-src/build"
g++ -std=c++20 -O2 -DNDEBUG ns3/radio.cc -I"$B/include" -L"$B/lib" -Wl,-rpath,"$B/lib" \
    -lns3.43-wifi -lns3.43-internet -lns3.43-mobility -lns3.43-network -lns3.43-core -o "$D/radio-v5"
