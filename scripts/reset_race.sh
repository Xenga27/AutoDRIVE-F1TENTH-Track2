#!/usr/bin/env bash
set -e

echo "Stop PID and Lap Counter before resetting."

read -r -p "Start a new race? [y/N]: " answer

[[ "$answer" == "y" || "$answer" == "Y" ]] || exit 0

mkdir -p "$HOME/track2_submission"
cd "$HOME/track2_submission"

B="backup_run_$(date +%Y%m%d_%H%M%S)"

mkdir -p "$B"

for f in pid_race.log lap_times.csv race_summary.txt; do
    if [ -f "$f" ]; then
        mv "$f" "$B/"
    fi
done

truncate -s 0 pid_race.log

echo "SUCCESS: Race data reset"
echo "Previous results preserved in $B"
