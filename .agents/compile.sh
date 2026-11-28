#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
./compile.sh "$@" >&2
echo '{"decision": "allow"}'
