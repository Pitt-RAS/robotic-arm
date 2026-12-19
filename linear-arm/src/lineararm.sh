#!/bin/bash
until pigs t >/dev/null 2>&1; do sleep 0.5; done
sleep 5
export DISPLAY=:0
export XDG_RUNTIME_DIR=/run/user/$(id -u)
cd /home/<user>/Desktop/LinearArm
exec /home/<user>/arm-venv/bin/python3.11 lineararm.py >> /home/<user>/lineararm.log 2>&1