#!/bin/bash
# Run the headless CoFlyers demo (see docker/octave/run_demo.m).
set -euo pipefail
cd "${HOME:-/tmp}"
exec octave-cli --no-gui --norc /opt/CoFlyers/docker/octave/run_demo.m
