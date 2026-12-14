#!/usr/bin/env bash
set -e

ROOT="$(cd "$(dirname "$0")/.." && pwd)"

mkdir -p "$HOME/track2_submission"

touch "$HOME/track2_submission/pid_race.log"

python3 "$ROOT/tools/lap_counter.py"
