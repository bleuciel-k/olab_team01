#!/usr/bin/env bash
# 操作用PCからラズベリーパイ上の認識・測距・走行制御を起動する。

set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"

if [ "${1:-}" = "usb-check" ]; then
  if command -v lsusb >/dev/null; then
    lsusb -t
  fi
  if command -v vcgencmd >/dev/null; then
    vcgencmd get_throttled
  fi
  set -o pipefail
  dmesg | grep -Ei 'usb.*(disconnect|reset|error|bandwidth)|under.?voltage|over.?current|uvcvideo|no space left'
  result=("${PIPESTATUS[@]}")
  if [ "${result[0]}" -ne 0 ]; then
    echo 'ラズベリーパイでカーネルログを確認してください（sudo dmesg）。' >&2
    exit 1
  fi
  exit 0
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
target=${ROVER_SSH:-pi@192.168.11.101}
socket="${XDG_RUNTIME_DIR:-$HOME}/.olab-rover-ssh"

if [ "${1:-}" = stop ] && [ -S "$socket" ]; then
  ssh -S "$socket" -O exit "$target"
  exit $?
fi

run_remote() {
  local archive
  local files=(run_all.sh camera_node.py camera_qos.py cam_sample.py
               wall_distance_node.py motion_controller.py motion_params.yaml)
  set -o pipefail
  archive=$(tar -C "$SCRIPT_DIR" -czf - "${files[@]}" | base64 | tr -d '\n') || return 1
  echo "[run_all] $target に接続し、ラズベリーパイ上で走行制御を開始します。"
  {
    printf '%s\n' "$archive"
    printf '%s\0' "$ROS_DOMAIN_ID" "${FRONT_ANGLE_DEG:-}" "${IMAGE_TOPIC:-/image_raw}" "$#" "$@"
    while sleep 0.2; do
      echo alive || break
    done
  } | ssh -T -M -S "$socket" -o ConnectTimeout=8 -o ServerAliveInterval=2 \
      -o ServerAliveCountMax=2 "$target" '
    set -eu
    exec 8>"$HOME/.olab-motion.lock"
    flock -n 8 || { echo "走行制御は起動済みです。" >&2; exit 1; }
    session=$(mktemp -d /tmp/olab-rover.XXXXXXXX)
    trap "rm -rf -- \"$session\"" EXIT
    IFS= read -r archive
    printf "%s" "$archive" | base64 -d | tar -xzf - -C "$session"
    bash "$session/run_all.sh" onboard
  '
  return "${PIPESTATUS[1]}"
}

case "${1:-}" in
  stop|camera|sensors|control|local|pc|onboard) ;;
  *) run_remote "$@"; exit $? ;;
esac

if [ "$1" = onboard ]; then
  # 引数はシェルコマンドとして評価せず、区切り文字で読み取る。
  for field in ROS_DOMAIN_ID FRONT_ANGLE_DEG IMAGE_TOPIC option_count; do
    IFS= read -r -d '' "$field" || exit 1
  done
  for ((i=0; i<option_count; i++)); do
    IFS= read -r -d '' option || exit 1
    set -- "$@" "$option"
  done
  USB_TIMING=true
fi

# ドライバーとは別のシェルでも ROS 2 の環境を読み込む。
if ! command -v ros2 >/dev/null; then
  for distro in "${ROS_DISTRO:-jazzy}" humble; do
    if [ -f "/opt/ros/$distro/setup.bash" ]; then
      set +u
      source "/opt/ros/$distro/setup.bash"
      set -u
      break
    fi
  done
fi

send_stop_cmd() {
  # ロボットに停止指令 (速度 0) を直接送信する
  if command -v ros2 >/dev/null 2>&1; then
    timeout 3 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
      "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
      >/dev/null 2>&1 || true
  fi
}

# `bash run_all.sh stop` で別ターミナルからも即時停止できるようにする
if [ "${1:-}" = "stop" ]; then
  echo "[run_all] 実行中のノードを停止し、ロボットに停止指令を送信します..."
  pkill -INT -f "motion_controller.py|wall_distance_node.py|cam_sample.py" 2>/dev/null || true
  sleep 0.5
  pkill -KILL -f "motion_controller.py|wall_distance_node.py|cam_sample.py" 2>/dev/null || true
  send_stop_cmd
  echo "[run_all] 停止しました。"
  exit 0
fi

if ! command -v ros2 >/dev/null; then
  echo "[run_all] ROS 2 が見つかりません。ROS 2 の環境を読み込んでください。" >&2
  exit 1
fi

PIDS=()
NAMES=()
CLEANED_UP=0

cleanup() {
  if [ "$CLEANED_UP" -eq 1 ]; then
    return
  fi
  CLEANED_UP=1

  echo ""
  echo "[run_all] 全ノードを停止し、停止指令を送信しています..."
  for pid in "${PIDS[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -TERM "$pid" 2>/dev/null || true
    fi
  done

  send_stop_cmd &
  sleep 0.5

  for pid in "${PIDS[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -KILL "$pid" 2>/dev/null || true
    fi
  done

  wait 2>/dev/null || true
  echo "[run_all] 全ノードを停止しました。"
}

start_camera() {
  local prefix
  prefix=$(ros2 pkg prefix camera_ros) || exit 1
  exec "$prefix/lib/camera_ros/camera_node" --ros-args \
    -r __node:=camera -p width:=320 -p height:=240 \
    -p 'FrameDurationLimits:=[100000,100000]' -p jpeg_quality:=75 \
    -p qos_overrides./camera/image_raw.publisher.reliability:=best_effort \
    -p qos_overrides./camera/image_raw.publisher.history:=keep_last \
    -p qos_overrides./camera/image_raw.publisher.depth:=1 \
    -p qos_overrides./camera/image_raw/compressed.publisher.reliability:=best_effort \
    -p qos_overrides./camera/image_raw/compressed.publisher.history:=keep_last \
    -p qos_overrides./camera/image_raw/compressed.publisher.depth:=1
}

if [ "${1:-}" = "camera" ]; then
  start_camera
fi

mode=pc
case "${1:-}" in
  pc|local|sensors|control|onboard)
    mode=$1
    shift
    ;;
esac

# 旧版のセンサーノードがロボット側で動いていても判定を混在させない。
camera_args=(--ros-args)
lidar_args=(--ros-args)
control_args=(--ros-args --params-file "$SCRIPT_DIR/motion_params.yaml")
if [ "$mode" = "onboard" ]; then
  camera_args+=(-r __node:=rover_camera_signs -r /sign_direction:=/olab_rover/sign_direction)
  lidar_args+=(-r __node:=rover_front_distance -r /dist_front:=/olab_rover/dist_front)
  control_args+=(-p sign_topic:=/olab_rover/sign_direction -p dist_front_topic:=/olab_rover/dist_front)
  echo "[run_all] 車載処理を開始します。カメラ入力 ${IMAGE_TOPIC}、距離入力 /scan"
elif [ "$mode" = "pc" ]; then
  IMAGE_TOPIC=${IMAGE_TOPIC:-/image_raw/compressed}
  camera_args+=(-r __node:=pc_camera_signs -r /sign_direction:=/olab_pc/sign_direction)
  lidar_args+=(-r __node:=pc_front_distance -r /dist_front:=/olab_pc/dist_front)
  control_args+=(-p sign_topic:=/olab_pc/sign_direction -p dist_front_topic:=/olab_pc/dist_front)
  echo "[run_all] 操作用PCで画像認識・距離計算・走行制御を開始します。"
fi

start_sensors() {
  if ! python3 -c 'import rclpy, cv2, cv_bridge, sensor_msgs.msg, std_msgs.msg'; then
    echo "[run_all] Python モジュールの読み込みに失敗しました。ROS 2 と OpenCV の環境を確認してください。" >&2
    exit 1
  fi

  # Check publishers only. A waiting subscriber also appears in ros2 topic list.
  if [ -z "${IMAGE_TOPIC:-}" ]; then
    echo "[run_all] カメラのトピックを確認しています..."
    IMAGE_TOPIC=$(python3 - <<'PY'
import time
import rclpy

rclpy.init()
node = rclpy.create_node('maze_camera_discovery')
try:
    time.sleep(2)
    for topic in ('/image_raw', '/camera/image_raw',
                  '/image_raw/compressed', '/camera/image_raw/compressed'):
        if node.count_publishers(topic):
            print(topic)
            break
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
    ) || exit 1
  fi

  trap cleanup EXIT
  trap 'exit 0' INT TERM HUP
  if [ -z "$IMAGE_TOPIC" ]; then
    if ros2 pkg prefix camera_ros >/dev/null 2>&1; then
      IMAGE_TOPIC=/camera/image_raw
      echo "[run_all] camera_ros ドライバーを起動します。"
      start_camera &
      PIDS+=($!)
      NAMES+=(camera_ros)
    else
      IMAGE_TOPIC=/image_raw
      echo "[run_all] camera_ros が見つからないため、/image_raw の配信を待ちます。" >&2
    fi
  fi
  echo "[run_all] カメラ入力は $IMAGE_TOPIC です。"

  use_tf=true
  if [ -n "${FRONT_ANGLE_DEG:-}" ]; then
    use_tf=false
  fi
  echo "[run_all] 正面距離の測定を開始します。"
  python3 "$SCRIPT_DIR/wall_distance_node.py" "${lidar_args[@]}" \
    -p "front_angle_deg:=${FRONT_ANGLE_DEG:-90}" -p "use_tf:=$use_tf" &
  PIDS+=($!)
  NAMES+=(wall_distance_node.py)

  echo "[run_all] cam_sample.py を起動します..."
  python3 "$SCRIPT_DIR/cam_sample.py" "${camera_args[@]}" \
    -p "image_topic:=$IMAGE_TOPIC" -p "show_image:=${SHOW_IMAGE:-false}" \
    -p "usb_timing:=${USB_TIMING:-false}" &
  PIDS+=($!)
  NAMES+=(cam_sample.py)

}

if [ "$mode" != "control" ]; then
  start_sensors
else
  echo "[run_all] ラズベリーパイで sh run_rover.sh を実行してください。"
  echo "[run_all] /sign_direction と /dist_front の配信を待ちます。"
fi

if [ "$mode" != "sensors" ]; then
  echo "[run_all] motion_controller.py (motion_params.yaml) を起動します..."
  python3 "$SCRIPT_DIR/motion_controller.py" "${control_args[@]}" "$@" &
  PIDS+=($!)
  NAMES+=(motion_controller.py)
  trap cleanup EXIT
  trap 'exit 0' INT TERM HUP
fi
echo "[run_all] 停止するには Ctrl+C または bash run_all.sh stop を実行してください。"
while true; do
  for index in "${!PIDS[@]}"; do
    if ! kill -0 "${PIDS[$index]}" 2>/dev/null; then
      wait "${PIDS[$index]}"
      result=$?
      echo "[run_all] ${NAMES[$index]} が終了しました（終了コード ${result}）。走行を停止します。" >&2
      exit "$result"
    fi
  done
  if [ "$mode" = onboard ]; then
    if ! IFS= read -r -t 1 heartbeat || [ "$heartbeat" != alive ]; then
      echo "[run_all] PC との接続が途切れたため停止します。" >&2
      exit 1
    fi
  else
    sleep 0.2
  fi
done
