#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
mkdir -p "$VELOCITY_ROOT/deps"
agent_src="$VELOCITY_ROOT/deps/agent/source"
if [[ ! -d "$agent_src/.git" ]]; then
 git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$agent_src"
 git -C "$agent_src" checkout --detach 57d086216d01ec43121845d385894a25987f8a2c
fi
[[ "$(git -C "$agent_src" rev-parse HEAD)" == 57d086216d01ec43121845d385894a25987f8a2c ]]
cmake -S "$agent_src" -B "$VELOCITY_ROOT/deps/agent/build" \
 -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$VELOCITY_ROOT/deps/agent/install"
cmake --build "$VELOCITY_ROOT/deps/agent/build" -j2
cmake --install "$VELOCITY_ROOT/deps/agent/build"
