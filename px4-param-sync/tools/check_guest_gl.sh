#!/usr/bin/env bash
set -euo pipefail

if ! command -v glxinfo >/dev/null 2>&1; then
  echo "glxinfo not found. Install it with: sudo apt install mesa-utils" >&2
  exit 1
fi

echo "Guest graphics summary"
echo

report="$(glxinfo -B)"
printf '%s\n' "$report" | awk '
  /direct rendering:/ ||
  /Accelerated:/ ||
  /Max core profile version:/ ||
  /Max compat profile version:/ ||
  /OpenGL vendor string:/ ||
  /OpenGL renderer string:/ ||
  /OpenGL version string:/ {
    print
  }
'

echo
if printf '%s\n' "$report" | grep -q "Accelerated: yes" && printf '%s\n' "$report" | grep -Eq "OpenGL version string: ([3-9]|[1-9][0-9])\."; then
  echo "Guest looks capable enough for Gazebo Ogre2."
else
  echo "Guest is still below the Ogre2 target."
  echo "Expected:"
  echo "  Accelerated: yes"
  echo "  OpenGL version string: 3.3+"
  echo "  Max compat profile version: 3.3+"
fi
