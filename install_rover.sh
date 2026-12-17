#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
target=${1:-pi@192.168.11.101}

# 既存のドライバーを一度だけ保存し、更新時にも上書きしない。
tar -cf - run_rover.sh run_all.sh camera_node.py camera_qos.py cam_sample.py wall_distance_node.py |
  ssh "$target" 'set -eu
    cd "$HOME"
    project="$HOME/.local/share/olab-rover"
    mkdir -p "$project"
    exec 9>"$project/rover.lock"
    flock -n 9 || { echo "ローバーを停止してから再実行してください。" >&2; exit 1; }
    staging=$(mktemp -d "$project/install.XXXXXXXX")
    tar -xf - -C "$staging"
    sh -n "$staging/run_rover.sh"
    bash -n "$staging/run_all.sh"
    if [ ! -s run_rover.sh ] || [ -L run_rover.sh ]; then
      echo "ホームに既存の run_rover.sh が必要です。" >&2
      exit 1
    fi
    if grep -qx "# olab-rover-launcher-v1" run_rover.sh; then
      test -s run_rover.original.sh || { echo "元の起動スクリプトがありません。" >&2; exit 1; }
    elif [ -e run_rover.original.sh ]; then
      cmp -s run_rover.sh run_rover.original.sh || { echo "既存のバックアップを確認してください。" >&2; exit 1; }
    else
      cp -p run_rover.sh run_rover.original.sh
    fi
    mv "$staging"/*.py "$staging/run_all.sh" "$project/"
    mv "$staging/run_rover.sh" run_rover.sh
    rmdir "$staging"
    echo "設定が完了しました。元のスクリプトは ~/run_rover.original.sh に保存されています。"
  '
