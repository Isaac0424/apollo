#!/usr/bin/env bash
# Parking lot in CARLA + Apollo. Run in WSL, normally through D:\AM_GJ\start_parking.ps1.
# usage: parking.sh start | parking.sh park <scenario>|--stall <id>
C=apollo_dev_isaac
P=/apollo/modules/carla_bridge/parking
BR='[p]ython main.py'
DV='[b]in/modules/dreamview/dreamview'
LOG=/tmp/bridge_stdout.log
D="docker exec -u isaac $C"
sh() { docker exec -u isaac $C bash -ic "$1" 2> >(grep -v 'job control\|terminal process\|tcsetattr' >&2) </dev/null; }

start() {
  timeout 3 bash -c '</dev/tcp/127.0.0.1/2000' 2>/dev/null || { echo "[ERR] CARLA is not listening on 127.0.0.1:2000"; exit 1; }
  docker start $C >/dev/null || exit 1
  # the bridge must be gone before the world changes; SIGINT lets it leave synchronous mode
  $D pkill -INT -f "$BR"
  for _ in $(seq 15); do $D pgrep -f "$BR" >/dev/null || break; sleep 1; done
  $D pgrep -f "$BR" >/dev/null && { echo "[ERR] the bridge does not stop"; exit 1; }
  sh "cd $P && python configure.py && python world.py build" || { echo "[ERR] could not build the lot"; exit 1; }
  if $D pgrep -f "$DV" >/dev/null; then
    echo "Dreamview is already running. If 'Carla Parking' or 'Complex Parking' is not in its lists, restart Dreamview"
  else
    docker exec -d -u isaac $C bash -ic 'cd /apollo && ./scripts/bootstrap.sh > /tmp/bootstrap.log 2>&1'
  fi
  $D rm -f $LOG
  docker exec -d -u isaac $C bash -ic "cd /apollo/modules/carla_bridge && CARLA_BRIDGE_CONFIG_DIR=$P/config exec python main.py > $LOG 2>&1"
  for _ in $(seq 60); do sleep 1; $D grep -qE 'All objects spawned|ERROR' $LOG 2>/dev/null && break; done
  $D grep -E 'All objects spawned|ERROR' $LOG | cut -c1-200
  echo
  echo "Dreamview http://localhost:8888 : choose mode 'Carla Parking' and map 'Complex Parking',"
  echo "switch on Routing, Prediction, Planning and Control, then: .\\start_parking.ps1 -Park basic"
}

park() {
  if [ "$1" != --stall ]; then            # moving actors, only if the scenario has some
    docker exec -d -u isaac $C bash -ic "cd $P && timeout 400 python world.py play $1 > /tmp/parking_play.log 2>&1"
  fi
  sh "cd $P && python park.py $*"
  r=$?
  $D pkill -INT -f '[w]orld.py play'
  return $r
}

case "$1" in
  start) start ;;
  park) shift; [ -n "$1" ] || { sh "cd $P && python park.py --list"; exit 2; }; park "$@" ;;
  *) echo "usage: $0 start | park <scenario> | park --stall <id>"; exit 2 ;;
esac
