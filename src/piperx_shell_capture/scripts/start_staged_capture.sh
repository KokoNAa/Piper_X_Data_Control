#!/usr/bin/env bash
# RC3 pilot group: continuous recording, teaching preparation, native replay.
set -eo pipefail
source "$HOME/agx_arm_ws/setup_piperx.bash"
set -u
export ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
config="$HOME/agx_arm_ws/rc3_capture_config/hardware.yaml"
data_root="$(python3 - "$config" <<'PY'
import sys
from piperx_shell_capture.core import load_config
print(load_config(sys.argv[1])['output_root'])
PY
)"
target="${2:-auto}"
if [[ "$target" == auto ]]; then
  target="$(python3 - "$data_root" <<'PY'
import json,sys
from pathlib import Path
from piperx_shell_capture.annotations import load_episode_metadata
from piperx_shell_capture.quality import inspect_episode
done=set(); pending=[]; quality_failed=[]
for path in Path(sys.argv[1]).glob('*/episode.json'):
    raw=json.loads(path.read_text())
    if raw.get('group_id')!='rc3_staged_pilot_layout_001_r01':continue
    meta=load_episode_metadata(path.parent)
    if meta.get('outcome')=='success':
        report=inspect_episode(path.parent,write=False)
        if report['data_quality_pass']:done.add(meta['target'])
        else:quality_failed.append(path.parent.name+': '+', '.join(report['errors']))
    elif meta.get('status') in ('recording','pending_annotation'):pending.append(path.parent.name)
if pending:sys.exit('本组有正在录制或尚未补标的数据，请先完成：'+', '.join(pending))
if quality_failed:sys.exit('本组有标注成功但质量未通过的数据，请先复核：'+'；'.join(quality_failed))
for color in ['red','blue','green']:
    if color not in done:
        print(color);break
else:sys.exit('本组红、蓝、绿均已完成；下一组需设置新布局与分组编号。')
PY
)"
fi
case "$target" in
  red) target_name=红色; target_block=中间红块 ;;
  blue) target_name=蓝色; target_block=左边蓝块 ;;
  green) target_name=绿色; target_block=右边绿块 ;;
  *) printf '目标必须为 red、blue、green 或 auto。\n' >&2; exit 2 ;;
esac
episode="${1:-rc3_staged_${target}_$(date +%Y%m%dT%H%M%S)}"
episode_path="$data_root/$episode"
command=(ros2 run piperx_shell_capture rc3_capture --config "$config" record
  --episode "$episode" --layout rc3_staged_pilot_layout_001 --group rc3_staged_pilot_layout_001_r01
  --target "$target" --layout-colors blue red green --repeat 1 --split pilot --operator operator01
  --mode native_replay --teach-after-choices --defer-contact-annotation)
cat <<GUIDE
RC3 两遍采集：左蓝、中红、右绿，目标${target_name}，触碰${target_block}

电脑从颜色提示开始连续录制。
choices_ready 后你手拖示教一遍；execute_ready 后再回放一遍作为正式动作。
接触/完成时间在录完后从两路录像补标。

开始前：本体上一轮记录/回放已经结束，机械臂静止；两路相机正常。
准备中性挡板和额外${target_name}提示样块。候选在提示阶段被两路视角完全遮住。

1. start 后：中央${target_name}提示可见，手退出，按 Enter 标 cue_start。
2. 展示 2 秒，Enter 标 cue_end 后移除提示；完全移出两路画面再 Enter 标 cue_removed。
3. 空白等 2 秒后揭开/摆准候选，左蓝、中红、右绿，Enter 标 choices_ready。
4. 看到 teaching_start：先 Enter，然后才用本体按钮开始手拖示教。
   对当前候选位置教一遍“触碰${target_block}”；录好并结束本体记录后回电脑输入 done。
   这一遍是准备段，不用在触碰时按键；起点停顿和接触保持按已验证的本体方式预留。
5. 候选按位置标记复原，手/工具退出，机械臂停稳至少 1 秒；Enter 标 execute_ready。
6. 再等 1 秒，Enter 标 execute_start。必须看到“正式录制已开始”的提示。
   然后你才现场按本体按钮回放，退开并观察，让它完整执行、停止。
7. 回到电脑再次输入 done。电脑关闭并保存数据，自动打开录像补标窗口。
8. 在正式回放中选“首次接触”和“保持完成”帧，选择真实结果，核对后保存。

原始文件保留两遍；训练导出排除示教准备段，不把准备时碰目标的画面当作记忆输入。
所有机械臂动作由你现场操作；电脑的 Enter、done、abort 都不会启动或停止机械臂。
本条先做流程试采，补标后仍需检查按钮入镜、启动运动和实际任务是否合格。
GUIDE
if [[ "${3:-}" == --preview ]]; then
  printf '预览命令：'; printf '%q ' "${command[@]}"; printf '\n'; exit 0
fi
while true; do
  read -r -p '场景与相机准备好后输入 start；q 退出：' answer || exit 0
  [[ "$answer" == q ]] && exit 0
  [[ "$answer" == start ]] && break
done
set +e
"${command[@]}"
capture_exit=$?
set -e
if [[ -f "$episode_path/episode.json" ]]; then
  status="$(python3 - "$episode_path/episode.json" <<'PY'
import json,sys
print(json.load(open(sys.argv[1]))['status'])
PY
)"
  if [[ "$status" == pending_annotation ]]; then
    printf '\n电脑录制已保存，接下来只看录像补标。\n'
    ros2 run piperx_shell_capture rc3_capture annotate "$episode_path" --annotator operator01
  else
    printf '\n本次录制状态：%s，退出码：%s。原文件已保留。\n' "$status" "$capture_exit"
  fi
fi
printf '\n本次数据目录：%s\n若尚未补标，可运行 rc3_capture annotate 再打开。\n' "$episode_path"
read -r -p '按 Enter 关闭本窗口。' unused || true
