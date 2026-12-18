#!/bin/sh
set -eu

# Vercel has no ROS installation. Keep the build tools outside the published dist directory.
unset PYTHONPATH PYTHONHOME
venv=node_modules/.xacro
python3 -m venv "$venv"
"$venv/bin/python" -m pip install --disable-pip-version-check xacro==2.1.1 PyYAML==6.0.3
export XACRO_EXECUTABLE="$venv/bin/xacro"
exec vite build
