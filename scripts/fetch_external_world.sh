#!/usr/bin/env bash
set -euo pipefail

# 按需拉取并校验开源静态 Gazebo World 资源至本地缓存目录（不提交至 Git 主分支）。
# 仅挂载静态 Worlds 与 Models，不执行第三方启动脚本或未知插件。

REPO_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
CACHE_DIR="${SKY_SENTINEL_EXTERNAL_WORLDS_DIR:-$REPO_ROOT/.cache/external_worlds}"
MANIFEST="$REPO_ROOT/config/external_worlds/manifest.json"
WORLD_ID="${1:-}"

if [[ -z "$WORLD_ID" || "$WORLD_ID" == "-h" || "$WORLD_ID" == "--help" ]]; then
  echo "用法: ./scripts/fetch_external_world.sh <aws_warehouse|ltu_cave>"
  exit 0
fi

python3 - "$MANIFEST" "$WORLD_ID" "$CACHE_DIR" <<'PY'
import json, subprocess, sys
from pathlib import Path

manifest_path, world_id, cache_dir = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
data = json.loads(manifest_path.read_text(encoding="utf-8"))
entry = next((w for w in data.get("worlds", []) if w.get("id") == world_id), None)
if not entry:
    print(f"未找到外部场景: {world_id}", file=sys.stderr)
    sys.exit(2)
if entry.get("status") == "deferred":
    print(f"场景 {world_id} 暂缓接入: {entry.get('notes')}", file=sys.stderr)
    sys.exit(2)

dest = cache_dir / world_id
cache_dir.mkdir(parents=True, exist_ok=True)
if dest.exists():
    print(f"外部场景已缓存: {dest}")
else:
    print(f"正在浅克隆 {entry['name_zh']} ({entry['license']}) -> {dest} ...")
    subprocess.check_call([
        "git", "clone", "--depth", "1", "--branch", entry["ref"], entry["repo_url"], str(dest)
    ])
world_file = dest / entry.get("world_entry", "")
models_dir = dest / entry.get("models_dir", "models")
print(f"License: {entry['license']} | Static-only: {entry.get('static_only')}")
print(f"World 文件: {world_file} (exists={world_file.is_file()})")
print(f"Models 目录: {models_dir} (exists={models_dir.is_dir()})")
print(f"GAZEBO_MODEL_PATH 附加项: {models_dir}")
PY
