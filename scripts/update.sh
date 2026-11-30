#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
mode="${1:---check}"
case "$mode" in
    --check|--apply) ;;
    *) echo 'Usage: ./piperx update [--check|--apply]' >&2; exit 2 ;;
esac
if ! git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    echo '更新需要 Git 工作副本，请使用 README 中的 git clone 命令。' >&2
    exit 1
fi
if [[ "$mode" == --apply ]]; then
    exec 9>"$root/.piperx-install.lock"
    flock -n 9 || { echo '工作台或安装进程正在使用工作区。' >&2; exit 1; }
fi
if [[ "$(git branch --show-current)" != main ]]; then
    echo '请切换到 main 分支再检查发行更新。' >&2
    exit 1
fi
git fetch --no-tags origin refs/heads/main:refs/remotes/origin/main
old="$(git rev-parse HEAD)"
next="$(git rev-parse refs/remotes/origin/main)"
if [[ "$old" == "$next" ]]; then
    printf '当前已是最新版本 %s (%s)。\n' "$(cat VERSION)" "${old:0:12}"
    exit
fi
if ! git merge-base --is-ancestor "$old" "$next"; then
    echo '本地与远端已分叉，请先核对本地提交。' >&2
    exit 1
fi
git log --oneline "$old..$next"
if [[ "$mode" == --check ]]; then
    echo '发现更新。关闭采集和遥操后，运行 ./piperx update --apply。'
    exit
fi
[[ -z "$(git status --porcelain)" ]] || { echo '请先保存 Git 工作区中的修改。' >&2; exit 1; }
/usr/bin/python3 scripts/check_idle.py
git merge --ff-only "$next"
if ! bash ./install.sh --skip-apt; then
    git reset --keep "$old"
    echo '构建未完成，已恢复原提交。查看安装输出后再尝试更新。' >&2
    exit 1
fi
printf '更新到 %s (%s)。\n' "$(cat VERSION)" "${next:0:12}"
