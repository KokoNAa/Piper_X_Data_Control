'use strict';
// Shared by the browser panel and the textured in-headset status card.
globalThis.QuestStatus = {
  hapticFlags(state) {
    return {
      engaged: state?.gate_open===true && ['following','tracking'].includes(state.phase),
      unreachable: state?.unreachable===true,
      protected: state?.protection_stop===true,
    };
  },
  hapticPulse(previous, next) {
    if(next.protected && !previous.protected)return [1,230];
    if(next.unreachable && !previous.unreachable)return [.75,115];
    if(next.engaged && !previous.engaged)return [.3,35];
    return null;
  },
  collection(state) {
    if(!state)return [];
    if(state.replay) {
      const {elapsed,duration,started}=state.replay;
      return ['真机回放 · '+state.strategy,
        started ? elapsed.toFixed(1)+' / '+duration.toFixed(1)+' 秒 · 松手停止' : '对齐录制起点 · 按住右握键播放',
        state.message,'按右摇杆退出回放'];
    }
    const progress=state.progress ? ' · 训练 '+state.progress : '';
    const headline=(state.recording?'● 录制中 · ':'采集策略 · ')+state.strategy+progress;
    const controls=state.recording ?
      '松开双握键 · 左 Y 下一阶段 · 右 B 保存'+(state.progress ? ' · 右 A 放弃' : '') :
      '松开双握键 · 右 A 选策略 · 右 B 开始'+(state.dual ? '' : ' · 按右摇杆回放');
    const instruction=state.recording ? state.stage+' · '+state.prompt : state.instruction;
    return [headline,instruction,controls,...(state.message ? [state.message] : [])];
  },
  hitsRecoveryButton(origin, direction, card, button) {
    if(direction[2]>=0)return false;
    const t=(-card.depth-origin[2])/direction[2];
    if(t<0)return false;
    const u=.5+(origin[0]+t*direction[0])/(2*card.halfWidth);
    const v=.5-(origin[1]+t*direction[1]-card.offsetY)/(2*card.halfHeight);
    return u>=button.x && u<=button.x+button.w && v>=button.y && v<=button.y+button.h;
  },
  wrapHudLine(text, width, measure) {
    const rows=[];
    let row='';
    for(const glyph of text) {
      if(row && measure(row+glyph)>width) {
        rows.push(row.trimEnd());
        row='';
      }
      if(row || glyph!==' ')row+=glyph;
    }
    if(row)rows.push(row.trimEnd());
    return rows;
  },
  rightFollow(state, side='right') {
    const arm=side==='left'?'左臂':'右臂', grip=side==='left'?'左握键':'右握键';
    if (!state) return ['等待 Ubuntu '+arm+'控制状态'];
    if (state.phase==='joint_limit') return [
      arm+'关节限位 · 动作暂停',
      String(state.reason || '').slice(0,46),
      '松开两侧握键；若实测超限，先把关节调回范围内',
      '待停稳并恢复 CAN 保持后，重新握键继续',
    ];
    if (state.phase==='recovery') return [
      '跟踪保护 · '+arm+'保持',
      String(state.reason || '').slice(0,46),
      '确认干涉已解除，松开两侧握键',
      '右手柄指向按钮，轻按扳机',
    ];
    const phase = {
      startup: '检查'+arm+'反馈', input: '输入丢失 · 保持，恢复后先松握键',
      calibrate: '松开双握键，按左手 X 校准', release: '先完全松开'+grip,
      ready: '已保持 · 可重新握住', following: arm+'跟随中',
      tracking: '等待实机跟上上一目标', holding: '请求保持当前位置', stopped: '已结束遥操',
    };
    const reason = {
      grip_released: grip+'已松开', input_lost: '手柄位置或连接中断',
      planned_limit: '触及规划边界', shutdown: '会话已结束', cycle_time_limit: '试动超时',
      'preview target approaches or crosses the J5/J6 zero region': 'J5/J6 接近零位保护区',
    };
    const gate = state.gate_open === true ? '入口开启' :
      state.gate_open === false ? '入口关闭' : '门控反馈缺失';
    const width = Number.isFinite(state.gripper_mm) ? state.gripper_mm.toFixed(1) + ' mm' : '未就绪';
    const goal = Number.isFinite(state.gripper_target_mm) ?
      ' / 目标 ' + state.gripper_target_mm.toFixed(1) + ' mm' : '';
    const label = state.phase === 'following' && !state.gate_open ?
      '正在接管' : (phase[state.phase] || '状态未知');
    const lines = [
      label + ' · ' + gate,
      '发令 ' + state.actual_hz.toFixed(1) + ' / ' + state.target_hz + ' Hz · ' +
        (Number.isInteger(state.firmware_percent) ? '固件 ' + state.firmware_percent + '%' :
          state.high_follow ? '请求高跟随' : '普通 Move J'),
      '夹爪实测 ' + width + goal,
    ];
    if (state.reason) lines.push((reason[state.reason] || state.reason).slice(0, 46));
    return lines;
  },
  dualFollow(left, right) {
    return ['left','right'].flatMap((side, index) => {
      const state=index===0?left:right;
      const title=index===0?'左臂':'右臂';
      const rows=this.rightFollow(state,side);
      if(!state || ['recovery','joint_limit'].includes(state.phase))return [title+' · '+rows[0], ...rows.slice(1,2)];
      const label=state.phase==='following' && state.gate_open===true ?
        '跟随中 · '+state.actual_hz.toFixed(1)+' Hz' : rows[0];
      const width=Number.isFinite(state.gripper_mm)?' · 夹爪 '+state.gripper_mm.toFixed(1)+' mm':'';
      return [title+' · '+label+width, ...(state.reason?[rows[3]]:[])];
    });
  },
  lines(state, now, receivedAt, connected, mode='immersive-vr') {
    const real = mode === 'immersive-ar';
    const title = real ? '现场透视 · 真机运动未启用' : '双臂虚拟遥操 · 仅仿真';
    if (!connected) return [title,'Ubuntu 数据连接断开', '虚拟双臂已保持，正在重新连接…'];
    if (!state || now - receivedAt > 1000) return [title,'等待 Ubuntu 状态数据', '请保持头显连接，虚拟手臂将保持'];
    const lines = [title, state.calibration.message];
    for (const side of ['left', 'right']) {
      const hand = state.hands[side], name = side === 'left' ? '左手' : '右手';
      lines.push(name + '：' + (real && hand.status === 'following' ? '虚拟模型跟随中' : hand.status_text));
      if (hand.valid && hand.button_values.length >= 2) {
        const values = hand.button_values;
        lines.push('  扳机 ' + values[0].toFixed(2) + '  侧握 ' + values[1].toFixed(2) +
          '  虚拟夹爪 ' + Math.round(hand.opening * 1000) + ' mm');
      }
    }
    lines.push(real ? '虚拟模型显示在电脑 RViz；松开侧握键即保持' : '红 X / 绿 Y / 蓝 Z；松开侧握键即保持');
    return lines;
  },
};
