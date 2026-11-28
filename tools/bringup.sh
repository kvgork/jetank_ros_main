#!/usr/bin/env bash
# JeTank full bring-up: robot stack + stereo camera + sock detector, each in
# its own environment, started detached (survives an SSH / Wi-Fi drop).
#
#   pixi run bringup              # real servos   (robot)
#   pixi run bringup -- mock      # mocked servos (robot-mock); tracks are live
#   pixi run bringup-status       # what is running + log paths
#   pixi run bringup-stop         # stop everything (SIGINT, then SIGTERM/KILL)
#
# Why three processes and not one launch file: the robot stack runs in the
# pixi default env, the CSI camera only works under system ROS (pixi's OpenCV
# has no GStreamer) and the detector needs the pixi `detect` env (torch). A
# launch file cannot switch environments per node.
#
# Logs: ~/jetank_logs/bringup-<time>/{camera,robot,detector}.log
set -u

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
STATE_DIR="${HOME}/.jetank_bringup"
PIDS="${STATE_DIR}/pids"
PIXI="$(command -v pixi || echo "${HOME}/.pixi/bin/pixi")"
MODEL="${SOCK_MODEL:-${HOME}/models/sock_real.pt}"
DOMAIN="${ROS_DOMAIN_ID:-42}"

running() { [[ -n "${1:-}" ]] && kill -0 "$1" 2>/dev/null; }

# Start one part detached, in a clean environment (no pixi / system ROS
# variables leak from the shell that ran this script).
start_part() {  # name log command...
  local name="$1" log="$2"; shift 2
  setsid env -i HOME="${HOME}" USER="${USER:-koen}" TERM="${TERM:-xterm}" \
    PATH="/usr/local/bin:/usr/bin:/bin:$(dirname "${PIXI}")" \
    ROS_DOMAIN_ID="${DOMAIN}" RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" \
    bash -c "cd '${WS}' && exec $*" >"${log}" 2>&1 < /dev/null &
  echo "${name} $!" >> "${PIDS}"
  echo "  ${name}: pid $!  log ${log}"
}

cmd_status() {
  if [[ ! -s "${PIDS}" ]]; then echo "bring-up: not running"; return 0; fi
  echo "bring-up (logs: $(cat "${STATE_DIR}/logdir" 2>/dev/null)):"
  while read -r name pid; do
    if running "${pid}"; then echo "  ${name}: running (pid ${pid})"
    else echo "  ${name}: STOPPED"; fi
  done < "${PIDS}"
}

cmd_stop() {
  if [[ ! -s "${PIDS}" ]]; then echo "bring-up: not running"; return 0; fi
  # Reverse order: detector, robot, camera. Each part is its own session
  # (setsid), so signal the whole process group.
  tac "${PIDS}" | while read -r name pid; do
    running "${pid}" && { echo "stopping ${name}"; kill -INT -- "-${pid}" 2>/dev/null; }
  done
  for _ in $(seq 1 15); do
    alive=0
    while read -r _n pid; do running "${pid}" && alive=1; done < "${PIDS}"
    [[ ${alive} -eq 0 ]] && break
    sleep 1
  done
  while read -r name pid; do
    if running "${pid}"; then
      echo "  ${name} did not stop, SIGTERM then SIGKILL"
      kill -TERM -- "-${pid}" 2>/dev/null; sleep 3; kill -KILL -- "-${pid}" 2>/dev/null
    fi
  done < "${PIDS}"
  rm -f "${PIDS}"
  echo "bring-up stopped"
}

cmd_start() {
  local mode="${1:-serial}" robot_task
  case "${mode}" in
    serial|real|"") robot_task="robot" ;;
    mock) robot_task="robot-mock" ;;
    *) echo "usage: bringup.sh [start] [serial|mock] | status | stop"; exit 2 ;;
  esac
  mkdir -p "${STATE_DIR}"
  if [[ -s "${PIDS}" ]]; then
    while read -r _n pid; do
      if running "${pid}"; then
        echo "bring-up is already running; 'pixi run bringup-status' / 'pixi run bringup-stop'"
        exit 1
      fi
    done < "${PIDS}"
    rm -f "${PIDS}"
  fi
  if ss -ltn 2>/dev/null | grep -q ':8080 '; then
    echo "port 8080 is in use (another robot / robot-mock running?) - stop it first"
    exit 1
  fi
  local logdir="${HOME}/jetank_logs/bringup-$(date +%Y%m%d-%H%M%S)"
  mkdir -p "${logdir}"; echo "${logdir}" > "${STATE_DIR}/logdir"
  echo "JeTank bring-up (${robot_task}, ROS_DOMAIN_ID=${DOMAIN})"

  start_part camera "${logdir}/camera.log" bash src/jetank_ros_main/tools/camera_sys.sh
  sleep 3
  start_part robot "${logdir}/robot.log" "'${PIXI}'" run "${robot_task}"
  if [[ -f "${MODEL}" ]]; then
    sleep 10
    start_part detector "${logdir}/detector.log" "'${PIXI}'" run -e detect detector
  else
    echo "  detector: skipped (no model at ${MODEL}; F10)"
  fi
  echo
  echo "Web UI: http://$(hostname -I | awk '{print $1}'):8080  (about 20 s)"
  echo "Status: pixi run bringup-status    Stop: pixi run bringup-stop"
  echo "Follow a log: tail -f ${logdir}/robot.log"
}

case "${1:-start}" in
  start) shift || true; cmd_start "${1:-serial}" ;;
  mock|serial|real) cmd_start "$1" ;;
  stop) cmd_stop ;;
  status) cmd_status ;;
  *) echo "usage: bringup.sh [start] [serial|mock] | status | stop"; exit 2 ;;
esac
