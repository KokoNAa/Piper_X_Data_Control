'use strict';
globalThis.QuestView = {
  build: 'passthrough_v3',
  settings(mode) {
    if (mode === 'immersive-ar') return {mode, clear:[0,0,0,0], drawSimulation:false};
    if (mode === 'immersive-vr') return {mode, clear:[.025,.045,.08,1], drawSimulation:true};
    throw Error('未知显示模式');
  },
  validateBlend(mode, blend) {
    this.settings(mode);
    if (mode === 'immersive-ar' && !['alpha-blend','additive'].includes(blend)) {
      throw Error('头显未提供透视背景，请退出并重新进入真实环境透视');
    }
  },
};
