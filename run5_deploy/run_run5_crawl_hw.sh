#!/usr/bin/env bash
# K1 skate controller: the run5_crawl joint program with the skate policies (sit down + foot lifts, kip-up on the skates,
# hands-behind inline skating forward / backward). Started at boot by run5-crawl.service -> run_run5_crawl_boot.sh; waits for X.
# Values below are the ones the policies were deployed with on the real robot (2026-11-28). See docs/DEPLOY.md.
set -eo pipefail

cd /opt/booster/Gait/custom/run5_deploy
source /opt/booster/BoosterRos2Interface/install/setup.bash
set -u

# ---- per robot
export K1_SWAP_STICKS=0           # 0: right stick = forward / back + turn, left stick = sideways (run mode). 1: swapped
export K1_ANKLE_ROLL_ALPHA=0.5    # ankle-roll target low-pass while running; 0.3 if the ankles chatter at 14-16 Hz
export K1_ANKLE_KD_SCALE=1.0      # ankle damping x while running; 1.5 on a robot whose ankles are less damped
export K1_SHOULDER_OUT=0          # arms out (rad) while running
export K1_WIFI_IFACE=wlan0        # the web page's Wi-Fi panel: this robot's client Wi-Fi card (wlan0 or wlP1p1s0)
export K1_HOTSPOT_SSID=""         # the robot's own hotspot name, shown on the web page's Wi-Fi panel
# export K1_SUDO_PW=...           # this robot's sudo password: controller priority (renice) and the Wi-Fi panel. Unset: both skipped
# export K1_BOARD_PW=...          # the camera board's root password: lets the web page reboot a black camera. Unset: skipped

# ---- skating (the values the real robot ran)
export K1_SKATEUP_KIP=1                                     # 穿好起身 (App, or D-pad up on the remote) = the kip-up policy
export K1_SITDOWN_ANKLE_KD=1.5 K1_SITDOWN_ANKLE_ALPHA=1.0   # sit-down: ankle damping x1.5, no ankle low-pass
export K1_KIP_ANKLE_KD=1.5 K1_KIP_ANKLE_ALPHA=0.3           # kip-up: the ankle rolls rang at 14 Hz while lying back (one robot)
export K1_TRACK_VX_MAX=1.2                                    # speed skating (App 速滑): full stick forward = 1.2 m/s
# speed skating turns with the sideways stick (App right stick, remote left stick left / right; K1_TRACK_SPLIT_STICKS=1)
# skate_mode.py defaults (change here if needed): K1_SKATE_VX_MAX=2.0 (full stick forward), K1_SKATE_FWD_CAP=1.5 (most the
# forward policy is asked for), K1_SKATE_VX_BACK=1.3 (full stick back), K1_SKATE_WZ_MAX=1.2 rad/s, K1_SKATE_ACCEL=1.0 and
# K1_SKATE_DECEL=1.0 m/s^2 (command ramps), K1_SKATE_ANKLE_KD=1.5

# FastDDS over UDP only: its shared-memory transport once deadlocked the joint publisher (robot left stiff). Keep this line.
export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/booster/Gait/custom/run5_deploy/fastdds_udp_only.xml

exec 9>/tmp/run5_hw.lock
if ! flock -n 9; then
  echo "a run5 controller is already running; refusing to start a second controller" >&2
  exit 1
fi

restart_marker=/tmp/run5_restart_after_b
rm -f "$restart_marker"
rm -f /tmp/run5_blackbox_trigger.json

mkdir -p logs/blackbox
python3 scripts/run5_blackbox_recorder.py >> logs/run5_blackbox_recorder.log 2>&1 &
blackbox_pid=$!
# web remote (phone / PC on the same Wi-Fi: http://<robot ip>:8080; scripts/k1_web.py, nice 15).
# The controller reads /dev/shm/k1_web beside the Booster remote; K1_WEB=0 skips both.
web_pid=""
if [[ "${K1_WEB:-1}" != "0" ]]; then
  # a k1_web restarted by hand (pid file) would hold the port: stop it first
  [[ -f /tmp/k1_web.pid ]] && kill "$(cat /tmp/k1_web.pid)" 2>/dev/null || true; sleep 0.3
  (set +ue; exec nice -n 15 python3 scripts/k1_web.py) >> logs/k1_web.log 2>&1 &
  web_pid=$!; echo "$web_pid" > /tmp/k1_web.pid
fi
cleanup_blackbox() {
  sleep 0.5
  kill "$blackbox_pid" $web_pid 2>/dev/null || true
  wait "$blackbox_pid" 2>/dev/null || true
}
trap cleanup_blackbox EXIT INT TERM

while true; do
  set +e
  # 11-12: the controller above everything else on the 4 shared cores (renice before X/A: the inference process forks
  # later and inherits it); a 0.2 s watchdog fired once while the CPU was saturated, so 0.5 s
  RUN5_CMD_WATCHDOG_S=0.5 python3 scripts/deploy.py \
    --task run5_crawl \
    --device cpu \
    --exit-mode damping &
  deploy_pid=$!
  if [[ -n "${K1_SUDO_PW:-}" ]]; then
    echo "$K1_SUDO_PW" | sudo -S -p "" renice -n -10 -p "$deploy_pid" >/dev/null 2>&1 || echo "renice failed (controller at normal priority)"
  else
    sudo -n renice -n -10 -p "$deploy_pid" >/dev/null 2>&1 || echo "renice skipped: set K1_SUDO_PW (controller at normal priority)"
  fi
  wait "$deploy_pid"
  status=$?
  set -e

  if [[ -f "$restart_marker" ]]; then
    rm -f "$restart_marker"
    echo "Damping after B or a safety stop; controller re-armed. Press X when ready."
    sleep 0.5
    continue
  fi

  exit "$status"
done
