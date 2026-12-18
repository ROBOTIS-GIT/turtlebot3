#!/usr/bin/env bash
set -eu

# All branches use the dependency versions from main.
curl --fail --silent --show-error --location --retry 3 \
  https://raw.githubusercontent.com/ROBOTIS-GIT/turtlebot3/main/turtlebot3_ci.repos \
  --output .github/turtlebot3_ci.repos

# Lyrical's setuptools no longer exposes tests_require to colcon.
if [[ -f /opt/ros/lyrical/setup.bash ]]; then
  defaults=$(mktemp)
  printf '%s\n' '{"test":{"python-testing":"pytest"}}' > "$defaults"
  echo "COLCON_DEFAULTS_FILE=$defaults" >> "$GITHUB_ENV"
fi
