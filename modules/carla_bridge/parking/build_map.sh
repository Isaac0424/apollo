#!/usr/bin/env bash
# Rebuild the parking map after changing lot.py. Run inside the Apollo container.
set -e
cd "$(dirname "$0")"
M=/apollo/modules/map/data/complex_parking; B=/apollo/bazel-bin/modules
python make_map.py $M
cd /apollo
rm -f $M/sim_map.* $M/routing_map.*
$B/map/tools/sim_map_generator --map_dir=$M --output_dir=$M >/tmp/parking_sim.log 2>&1 &
$B/routing/topo_creator/topo_creator --flagfile=modules/routing/conf/routing.conf --map_dir=$M >/tmp/parking_topo.log 2>&1 &
wait
[ -s $M/sim_map.bin ] && [ -s $M/routing_map.bin ] && echo "sim_map and routing_map OK" || { tail -5 /tmp/parking_sim.log /tmp/parking_topo.log; exit 1; }
