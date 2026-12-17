#!/usr/bin/env bash
# Save the places marked on real_map2_fixed_v2.pgm into the locations file.
# Usage: bash save_real_map2_locations.sh ~/service_bot/maps/real_map2.yaml
# (the YAML that Nav2's map_server loads for real_map2_fixed_v2.pgm)
set -e
M=${1:?give the path to your real_map2 .yaml}
s() { ros2 run service_bot_navigation save_location "$1" --pixel "$2" "$3" --map-yaml "$M" --map-name real_map2; }

s home            174  544
s water_filter_1  174  511
s lift            433 1199
s lift_6          381 1166
s water_filter_2  260 1569
s gym             622 1468
s water_filter_3  691 1518
s cabin           553  544

ros2 run service_bot_navigation save_location --list
