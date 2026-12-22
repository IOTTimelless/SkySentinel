#!/usr/bin/env bash
set -euo pipefail

# Clean up SkySentinel caches and enforce size/age retention on local logs/
# so repeated simulation and test runs do not grow unbounded.

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAX_LOGS_MB=256
KEEP_DAYS=3
DRY_RUN=false
CLEAN_ALL_LOGS=false

usage() {
  cat <<'EOF'
Usage: scripts/cleanup_logs.sh [options]

Options:
  --max-logs-mb <N>   Max total size of logs/ after pruning (default: 256)
  --keep-days <N>     Remove logs/ entries older than N days (default: 3)
  --all-logs          Remove all entries under logs/
  --dry-run           Show what would be removed without deleting
  -h, --help          Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --max-logs-mb)
      MAX_LOGS_MB="$2"
      shift 2
      ;;
    --keep-days)
      KEEP_DAYS="$2"
      shift 2
      ;;
    --all-logs)
      CLEAN_ALL_LOGS=true
      shift
      ;;
    --dry-run)
      DRY_RUN=true
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

remove_path() {
  local target="$1"
  if [[ "$DRY_RUN" == true ]]; then
    echo "[dry-run] rm -rf $target"
  else
    rm -rf "$target"
  fi
}

echo "Cleaning SkySentinel caches under: $REPO_ROOT"

# 1. Remove stray root-level colcon log/ and pytest cache
for stray in "$REPO_ROOT/log" "$REPO_ROOT/.pytest_cache"; do
  if [[ -e "$stray" ]]; then
    remove_path "$stray"
  fi
done

# 2. Prune Python bytecode caches outside .git
while IFS= read -r -d '' pycache; do
  remove_path "$pycache"
done < <(find "$REPO_ROOT" -path "$REPO_ROOT/.git" -prune -o \( -name '__pycache__' -o -name '*.pyc' -o -name '*.pyo' \) -print0)

# 3. Keep only the latest 5 colcon build log directories under drone_ws/log
COLCON_LOG_DIR="$REPO_ROOT/drone_ws/log"
if [[ -d "$COLCON_LOG_DIR" ]]; then
  mapfile -t colcon_dirs < <(find "$COLCON_LOG_DIR" -mindepth 1 -maxdepth 1 -type d -printf '%T@ %p\n' | sort -nr | awk '{print $2}')
  if (( ${#colcon_dirs[@]} > 5 )); then
    for old_dir in "${colcon_dirs[@]:5}"; do
      remove_path "$old_dir"
    done
  fi
fi

# 4. Prune ROS 2 logs in ~/.ros/log if present (keep latest 5)
ROS_LOG_DIR="${ROS_LOG_DIR:-$HOME/.ros/log}"
if [[ -d "$ROS_LOG_DIR" ]]; then
  mapfile -t ros_entries < <(find "$ROS_LOG_DIR" -mindepth 1 -maxdepth 1 -printf '%T@ %p\n' | sort -nr | awk '{print $2}')
  if (( ${#ros_entries[@]} > 5 )); then
    for old_entry in "${ros_entries[@]:5}"; do
      remove_path "$old_entry"
    done
  fi
fi

# 5. Enforce retention policy on logs/
LOGS_DIR="$REPO_ROOT/logs"
if [[ -d "$LOGS_DIR" ]]; then
  if [[ "$CLEAN_ALL_LOGS" == true ]]; then
    while IFS= read -r -d '' entry; do
      remove_path "$entry"
    done < <(find "$LOGS_DIR" -mindepth 1 -maxdepth 1 -print0)
  else
    # 5a. Age-based pruning
    if (( KEEP_DAYS >= 0 )); then
      while IFS= read -r -d '' expired; do
        remove_path "$expired"
      done < <(find "$LOGS_DIR" -mindepth 1 -maxdepth 1 -mtime +"$((KEEP_DAYS - 1))" -print0 2>/dev/null || true)
    fi

    # 5b. Size-based LRU pruning
    max_kb=$(( MAX_LOGS_MB * 1024 ))
    current_kb=$(du -sk "$LOGS_DIR" | awk '{print $1}')
    if (( current_kb > max_kb )); then
      mapfile -t oldest_entries < <(find "$LOGS_DIR" -mindepth 1 -maxdepth 1 -printf '%T@ %p\n' | sort -n | awk '{print $2}')
      for entry in "${oldest_entries[@]}"; do
        (( current_kb <= max_kb )) && break
        entry_kb=$(du -sk "$entry" | awk '{print $1}')
        remove_path "$entry"
        current_kb=$(( current_kb - entry_kb ))
      done
    fi
  fi
fi

if [[ -d "$LOGS_DIR" ]]; then
  echo "Remaining logs/ size: $(du -sh "$LOGS_DIR" | awk '{print $1}')"
fi
