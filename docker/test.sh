#!/usr/bin/env bash
set -eo pipefail

# Get the list of package names from directories in ros2_ws/src
pkg_list=$(ls ros2_ws/src | grep -v '^\.' | tr '\n' ' ')
echo "Packages found for installation:"
for pkg in $pkg_list; do
  echo "  $pkg"
done

pkg_test=$(echo "$pkg_list" | tr ' ' '|')

# verify the ros2 packages were installed and output contains 'jetracer_ros'
output=$(docker run -t --rm --network=host --privileged --runtime=nvidia \
  $DOCKER_TAG \
    /bin/bash -c 'ros2 pkg list | grep -E "'"$pkg_test"'"')

# add any packages that aren't in the output to missing_pkgs
missing_pkgs=()
for pkg in $pkg_list; do
  if [[ "$output" != *"$pkg"* ]]; then
    missing_pkgs+=("$pkg")
  fi
done

# test for any missing packages
if [ ${#missing_pkgs[@]} -eq 0 ]; then
  echo -e "\e[32mTest passed: All required packages found in output.\e[0m"
#   echo "$output"
else
  echo -e "\e[31mTest failed: Missing packages: ${missing_pkgs[*]}\e[0m"
  exit 1
fi
