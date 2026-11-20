#!/bin/bash
set -u
root=/home/ubuntu/dexhand/build/nearfix
unit=$1
shift
cd "$root/tree" || exit 1
export GAMEPAD_VLA_WORKSPACE=/home/ubuntu/gamepad_vla
export XBOX_GAMEPAD_PHYSICS_RESOURCES=/home/ubuntu/gamepad_vla/assets/xbox_gamepad_physics_v0.4.3/resources
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
printf '%q ' "$@" > "$root/output/$unit.command"
printf '\n' >> "$root/output/$unit.command"
if [ -f "$1" ]; then
    cp "$1" "$root/output/$unit.script.py"
    sha256sum "$root/output/$unit.script.py" > "$root/output/$unit.script.sha256"
fi
timeout 590 /usr/bin/time -f 'wall_seconds=%e\nexit_code=%x' -o "$root/output/$unit.time" env -u PYTHONPATH /home/ubuntu/gamepad_vla/envs/sapien-3.0.3concon-xgp0.4.3-py310/bin/python "$@" > "$root/output/$unit.log" 2>&1
result=$?
printf 'unit_exit_code=%s\n' "$result" >> "$root/output/$unit.time"
cat "$root/output/$unit.time"
exit "$result"
