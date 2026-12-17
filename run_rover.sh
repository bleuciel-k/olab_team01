#!/bin/sh
# olab-rover-launcher-v1
set -u
cd "$HOME" || exit 1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"
export IMAGE_TOPIC="${IMAGE_TOPIC:-/image_raw}"
project="$HOME/.local/share/olab-rover"
driver="$HOME/run_rover.original.sh"
if [ ! -f "$driver" ] || [ ! -f "$project/run_all.sh" ]; then
  echo "操作用PCで bash install_rover.sh を実行してください。" >&2
  exit 1
fi

exec 9>"$project/rover.lock"
if ! flock -n 9; then
  echo "ローバーはすでに起動しています。" >&2
  exit 1
fi

echo "センサー処理を開始します（ROS_DOMAIN_ID=${ROS_DOMAIN_ID}）。"
bash "$project/run_all.sh" sensors 9>&- &
sensors=$!
stop_sensors() {
  kill -TERM "$sensors" 2>/dev/null || true
  wait "$sensors" 2>/dev/null || true
}
trap stop_sensors EXIT
trap 'exit 130' INT TERM HUP

# 元の起動スクリプトを端末のフォアグラウンドで実行する。
sh "$driver" "$@" 9>&-
status=$?
if [ "$status" -ne 0 ]; then
  exit "$status"
fi
# ドライバーをバックグラウンドで起動する構成にも対応する。
wait "$sensors"
