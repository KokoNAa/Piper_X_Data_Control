'use strict';
const button = document.getElementById('enter'), status = document.getElementById('status');
const canvas = document.getElementById('canvas');
const viewSelect = document.getElementById('viewMode');
const pageParams = new URLSearchParams(location.search);
const trialToken = pageParams.get('right_j1_trial');
const rightJ1Trial = /^[a-f0-9]{32}$/.test(trialToken || '');
const bidirectionalTrial = rightJ1Trial && pageParams.get('j1_check') === 'two_way';
const workspaceTrial = rightJ1Trial && pageParams.get('j1_check') === 'workspace';
const continuousFollow = workspaceTrial && pageParams.get('continuous') === '1';
const dualFollow = continuousFollow && pageParams.get('dual') === '1';
const replayOnly = continuousFollow && pageParams.get('replay_only') === '1';
const firmwareTrial = continuousFollow && pageParams.get('firmware_trial') === '1';
const wristCrossing = continuousFollow && pageParams.get('wrist_crossing') === '1';
const stairvlaFollow = continuousFollow && pageParams.get('follow_mode') === 'stairvla';
const multiJointTrial = rightJ1Trial && (pageParams.get('j1_check') === 'multi' || workspaceTrial);
const trialTitle = dualFollow ? (stairvlaFollow ? '双臂高跟随模式' : '双臂连续遥操') : stairvlaFollow ? '右臂高跟随模式' : replayOnly ? '右臂真机回放' : firmwareTrial ? '100% 固件速度试动' : continuousFollow ? '右臂连续遥操' : workspaceTrial ? '右臂工作区续握试动' : multiJointTrial ? '右臂多轴连续试动' :
  bidirectionalTrial ? '右臂 J1 双向试动' : '右臂 J1 单次试动';
const trialInstruction = dualFollow ?
  '左右红 X 各对准对应臂前方，松双握键按左 X；各侧握键接管，扳机调夹爪' : firmwareTrial ?
  '左 X 校准 · 右握键单次试动 · 松手保持' : continuousFollow ?
  '左 X 校准 · 右握键接管 · 右扳机开合夹爪' :
  multiJointTrial ?
  '松开双握键，按左手 X 校准；按住右握键跟随，松手保持。按现场提示重新握住。' :
  bidirectionalTrial ?
  '按现场提示分别上移、下移右手约 6 cm；每次先松开再握住右侧握键。' :
  '等现场确认开始后，先松开右侧握键，再按住并缓慢向上移动右手柄约 5 cm。松手即停止。';
const requestedSpeed = Number(pageParams.get('follow_speed'));
const workspaceSpeed = [3, 5, 8].includes(requestedSpeed) ? requestedSpeed : 3;
const followProfile = continuousFollow && pageParams.get('follow_hz') === '30' ?
  '目标 30 Hz · ' + (pageParams.get('follow_mode') === 'high' ? '高跟随试用 · ' : '') : '';
const trialLimit = stairvlaFollow ? '目标 30 Hz · 固件 100% 高跟随' : firmwareTrial ? '30 Hz · 主机上限 8°/s · 单次约 5 秒 · 禁用夹爪' : workspaceTrial ? followProfile + '常规速度上限 ' + workspaceSpeed + '°/s' +
  (wristCrossing ? ' · 腕轴过零使用 18°/s 档' : '') :
  multiJointTrial ? '腕端 15 mm · 关节速度上限 3°/s' :
  bidirectionalTrial ? '每段最多 0.80°' : '单次最多 0.30°';
if (rightJ1Trial) {
  document.querySelector('h1').textContent = 'Quest 3 · ' + trialTitle;
  document.getElementById('controlInstructions').textContent = trialInstruction;
  document.getElementById('controlScope').textContent = trialLimit + '。';
  document.getElementById('motionNotice').textContent = dualFollow ? '松开哪侧握键，对应实机手臂即停止。' : continuousFollow ? '此页面可控制实机右臂。' :
    '收到现场确认后，右臂可能实际运动。';
  viewSelect.querySelector('[value="immersive-vr"]').remove();
}
const supportedModes = {'immersive-ar':false,'immersive-vr':false};
let viewMode = 'immersive-ar';
let socket, session = null, reference, seq = 0, referenceId = 0, state = null, lastSend = 0, placement = null;
let stateReceivedAt = 0, connected = false, lastHudUpdate = -Infinity, lastHudText = '';
let startupError = '';
let sessionId = crypto.randomUUID();
let rightControllerTracked = false;
let rightFollowState = null, leftFollowState = null;
let triggerDown = false, recoveryHover = false, pendingRecovery = null;
const hapticState = {left:QuestStatus.hapticFlags(null),right:QuestStatus.hapticFlags(null)};
function recoveryTicket() {
  return [rightFollowState,leftFollowState].find(state=>state?.phase==='recovery' && state.recovery_ticket)?.recovery_ticket;
}
function statusLines() {
  if (dualFollow) return ['现场透视 · ' + trialTitle,
    ...(connected ? QuestStatus.dualFollow(leftFollowState,rightFollowState) : ['Ubuntu 数据连接断开']),
    ...(session?.visibilityState==='visible-blurred' ? ['收起 Quest 系统菜单，回到透视页面'] :
      recoveryTicket() ? ['松开双握键，右手柄指向「恢复控制」'] : [
      '对准两臂前方，松开双握键按左 X',
      '各手只控同侧 · 侧握接管 · 扳机调夹爪',
      ...QuestStatus.collection(connected ? rightFollowState?.collection : null)]),
  ];
  if (continuousFollow) {
    const collection=rightFollowState?.collection;
    if(collection?.replay)return [...QuestStatus.collection(collection), ...QuestStatus.rightFollow(rightFollowState)];
    return [
      '现场透视 · ' + trialTitle,
      ...(connected ? QuestStatus.rightFollow(rightFollowState) : ['Ubuntu 数据连接断开']),
      ...(['recovery','joint_limit'].includes(rightFollowState?.phase) ? [] :
        [rightControllerTracked ? trialInstruction : '右手柄未跟踪，恢复后先松开握键',
          ...(rightFollowState?.firmware_selectable && rightFollowState.phase==='ready' ?
            ['松开双握键 · 按左摇杆切换 10% / 100%'] : []),
          ...QuestStatus.collection(collection)]),
    ];
  }
  if (rightJ1Trial) return [
    '现场透视 · ' + trialTitle,
    connected ? (continuousFollow ?
      (rightControllerTracked ? '右手柄已跟踪' : '右手柄未跟踪，恢复后先松开握键') :
      '等现场确认开始') : 'Ubuntu 数据连接断开',
    trialInstruction,
    trialLimit + ' · 松手停止'
  ];
  return QuestStatus.lines(state,performance.now(),stateReceivedAt,connected,viewMode);
}
function event(name, detail) {
  fetch('/api/event', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({event:name, detail:JSON.stringify(detail)})}).catch(function(){});
}
function connect() {
  const follow = continuousFollow ? '?right_j1_trial=' + trialToken : '';
  socket = new WebSocket('ws://' + location.host + '/ws' + follow);
  socket.onopen = function(){connected=true; event('websocket_open',{});};
  socket.onclose = function(){connected=false;state=null;rightFollowState=null;leftFollowState=null;setTimeout(connect,1500);};
  socket.onmessage = function(message) {
    const data=JSON.parse(message.data);
    rightFollowState = data.right_follow || null;
    leftFollowState = dualFollow ? data.left_follow || null : null;
    for(const side of ['right','left']) {
      const follow=side==='right'?rightFollowState:leftFollowState;
      const nextHaptics=QuestStatus.hapticFlags(follow);
      const pulse=QuestStatus.hapticPulse(hapticState[side],nextHaptics);
      hapticState[side]=nextHaptics;
      if(!pulse || session?.visibilityState!=='visible')continue;
      const pad=Array.from(session.inputSources).find(source=>!source.hand && source.handedness===side && source.gamepad);
      const gamepad=pad?.gamepad;
      const actuator=gamepad?.hapticActuators?.[0];
      if(actuator?.pulse) {
        Promise.resolve(actuator.pulse(...pulse))
          .then(success=>event('haptic_pulse',{side,duration_ms:pulse[1],success})).catch(()=>{});
      }

    }
    if(data.state) {
      state=data.state;
      stateReceivedAt=performance.now();
    }
  };
}
connect();
if (dualFollow) event('dual_page_loaded', {title:trialTitle});
setInterval(function(){status.textContent=startupError || statusLines().join('\n');},150);
window.addEventListener('error',function(error){event('javascript_error',{message:error.message,stack:error.error?error.error.stack:''});});
window.addEventListener('unhandledrejection',function(error){event('promise_error',{message:String(error.reason)});});
function poseData(pose) {
  if(!pose)return {valid:false};
  const p=pose.transform.position,q=pose.transform.orientation;
  return {valid:!pose.emulatedPosition,position:[p.x,p.y,p.z],quaternion:[q.x,q.y,q.z,q.w]};
}
function release() {
  if(socket && socket.readyState===WebSocket.OPEN)socket.send(JSON.stringify({
    source:'quest_webxr',client_build:QuestView.build,session_id:sessionId,reference_id:referenceId,seq:seq++,
    right_j1_trial:rightJ1Trial ? trialToken : undefined,hands:{},head:{valid:false}}));
}
const gl=canvas.getContext('webgl',{xrCompatible:true,alpha:true,premultipliedAlpha:true,antialias:true});
function shader(type,source) {
  const s=gl.createShader(type);gl.shaderSource(s,source);gl.compileShader(s);
  if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));
  return s;
}
let program,buffer,locPosition,locColor,locMatrix,hudProgram,hudBuffer,hudTexture,hudMatrix,hudPosition,hudUV;
const hudCanvas=document.createElement('canvas');hudCanvas.width=1536;hudCanvas.height=640;
const hudContext=hudCanvas.getContext('2d');
const passthroughHud={halfWidth:.46,halfHeight:.216,offsetY:.33,depth:1.15};
const simulationHud={halfWidth:.48,halfHeight:.20,offsetY:.42,depth:1.35};
const recoveryButton={x:.23,y:.72,w:.54,h:.19};
if(gl) {
  program=gl.createProgram();
  gl.attachShader(program,shader(gl.VERTEX_SHADER,'attribute vec3 p;attribute vec3 c;uniform mat4 vp;varying vec3 color;void main(){gl_Position=vp*vec4(p,1.0);color=c;}'));
  gl.attachShader(program,shader(gl.FRAGMENT_SHADER,'precision mediump float;varying vec3 color;void main(){gl_FragColor=vec4(color,1.0);}'));
  gl.linkProgram(program);
  if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));
  buffer=gl.createBuffer();locPosition=gl.getAttribLocation(program,'p');locColor=gl.getAttribLocation(program,'c');locMatrix=gl.getUniformLocation(program,'vp');
  hudProgram=gl.createProgram();
  gl.attachShader(hudProgram,shader(gl.VERTEX_SHADER,'attribute vec3 p;attribute vec2 uv;uniform mat4 vp;varying vec2 tex;void main(){gl_Position=vp*vec4(p,1.0);tex=uv;}'));
  gl.attachShader(hudProgram,shader(gl.FRAGMENT_SHADER,'precision mediump float;uniform sampler2D card;varying vec2 tex;void main(){gl_FragColor=texture2D(card,tex);}'));
  gl.linkProgram(hudProgram);
  if(!gl.getProgramParameter(hudProgram,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(hudProgram));
  hudPosition=gl.getAttribLocation(hudProgram,'p');hudUV=gl.getAttribLocation(hudProgram,'uv');hudMatrix=gl.getUniformLocation(hudProgram,'vp');
  hudBuffer=gl.createBuffer();hudTexture=gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D,hudTexture);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE);
}
function multiply(a,b) {
  const out=new Float32Array(16);
  for(let col=0;col<4;col++)for(let row=0;row<4;row++)for(let k=0;k<4;k++)out[col*4+row]+=a[k*4+row]*b[col*4+k];
  return out;
}
function displayedPoint(p) {
  const x=-p[1],z=-p[0]-.9,c=Math.cos(placement.yaw),s=Math.sin(placement.yaw);
  return [placement.x+c*x+s*z,placement.y+p[2],placement.z-s*x+c*z];
}
function rotate(q,p) {
  const x=q[0],y=q[1],z=q[2],w=q[3],v=p;
  const t=[2*(y*v[2]-z*v[1]),2*(z*v[0]-x*v[2]),2*(x*v[1]-y*v[0])];
  return [v[0]+w*t[0]+y*t[2]-z*t[1],v[1]+w*t[1]+z*t[0]-x*t[2],v[2]+w*t[2]+x*t[1]-y*t[0]];
}
function toViewer(matrix, vector, w) {
  return [0,1,2].map(i=>matrix[i]*vector[0]+matrix[i+4]*vector[1]+matrix[i+8]*vector[2]+matrix[i+12]*w);
}
function recoveryInput(viewer, hands, ray, time) {
  const right=hands.right, left=hands.left;
  const pressed=right?.buttons[0]?.pressed===true;
  const ticket=recoveryTicket();
  const released=right?.valid && left?.valid &&
    right.buttons[1]?.value<.25 && left.buttons[1]?.value<.25;
  recoveryHover=false;
  if(ticket && connected && viewer && ray && released) {
    const inverse=viewer.transform.inverse.matrix;
    recoveryHover=QuestStatus.hitsRecoveryButton(toViewer(inverse,ray.origin,1),
      toViewer(inverse,ray.direction,0),passthroughHud,recoveryButton);
    if(recoveryHover && pressed && !triggerDown)pendingRecovery={ticket,time,referenceId};
  }
  triggerDown=pressed;
  if(pendingRecovery && (!released || pendingRecovery.ticket!==ticket ||
      pendingRecovery.referenceId!==referenceId || time-pendingRecovery.time>350))pendingRecovery=null;
}
function paintHud(time) {
  if(time-lastHudUpdate<100)return;
  lastHudUpdate=time;
  const showRecovery=!!recoveryTicket();
  const lines=statusLines(), text=[viewMode,showRecovery,recoveryHover,...lines].join('\n');
  if(text===lastHudText)return;
  lastHudText=text;
  const real=viewMode==='immersive-ar';
  const collectionView=real && !showRecovery && !!rightFollowState?.collection;
  const height=collectionView?900:real?720:640;
  if(hudCanvas.height!==height)hudCanvas.height=height;
  hudContext.fillStyle=real?'#101822':'#101c2a';
  hudContext.fillRect(0,0,hudCanvas.width,hudCanvas.height);
  hudContext.textBaseline='top';
  if(real) {
    const maxWidth=hudCanvas.width-88;
    let y=28;
    lines.forEach(function(line,i){
      const size=i===0 ? 62 : collectionView || dualFollow ? 48 : 54;
      hudContext.font='700 '+size+'px system-ui, sans-serif';
      hudContext.fillStyle=i===0?'#bce8ff':i===1?'#ffe09a':'#ffffff';
      const rows=QuestStatus.wrapHudLine(line,maxWidth,text=>hudContext.measureText(text).width);
      const visible=collectionView && rows.length>2 ? [rows[0],rows[1].slice(0,-1)+'…'] : rows;
      for(const row of visible) {
        hudContext.fillText(row,44,y);
        y+=size+15;
      }
    });
    if(showRecovery) {
      const {x,y,w,h}=recoveryButton;
      hudContext.fillStyle=recoveryHover?'#f3d48b':'#bddef6';
      hudContext.fillRect(x*hudCanvas.width,y*height,w*hudCanvas.width,h*height);
      hudContext.font='700 62px system-ui, sans-serif';
      hudContext.fillStyle='#101822';
      hudContext.textAlign='center';
      hudContext.textBaseline='middle';
      hudContext.fillText('恢复遥操',(x+w/2)*hudCanvas.width,(y+h/2)*height);
      hudContext.textAlign='left';
    }
  } else {
    hudContext.font='36px system-ui, sans-serif';
    lines.forEach(function(line,i){
      hudContext.fillStyle=i===0?'#7acaff':i===1?'#ffd086':'#eef5ff';
      hudContext.fillText(line,32,24+i*69,1472);
    });
  }
  gl.activeTexture(gl.TEXTURE0);gl.bindTexture(gl.TEXTURE_2D,hudTexture);
  gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,gl.RGBA,gl.UNSIGNED_BYTE,hudCanvas);
}
function render(frame,viewer,hands,time,recoveryRay) {
  const presentation=QuestView.settings(viewMode);
  if(!placement) {
    const p=viewer.transform.position,q=viewer.transform.orientation;
    placement={x:p.x,y:p.y-.65,z:p.z,yaw:Math.atan2(2*(q.w*q.y+q.x*q.z),1-2*(q.y*q.y+q.x*q.x))};
  }
  const vertices=[];
  function line(a,b,color){vertices.push(...a,...color,...b,...color);}
  function worldLine(a,b,color){line(displayedPoint(a),displayedPoint(b),color);}
  if(presentation.drawSimulation) {
    for(let x=-.2;x<=.801;x+=.2)worldLine([x,-.85,-.03],[x,.85,-.03],[.22,.3,.4]);
    for(let y=-.8;y<=.801;y+=.2)worldLine([-.2,y,-.03],[.8,y,-.03],[.22,.3,.4]);
    worldLine([0,0,.02],[.32,0,.02],[1.,.2,.2]);
    worldLine([.32,0,.02],[.26,.035,.02],[1.,.2,.2]);worldLine([.32,0,.02],[.26,-.035,.02],[1.,.2,.2]);
    if(state)for(const side of ['left','right']) {
      const points=state.hands[side].points,color=side==='left'?[.2,.65,1.]:[1.,.35,.2];
      for(let i=1;i<points.length;i++)worldLine(points[i-1],points[i],color);
    }
  }
  for(const side of ['left','right'])if(hands[side] && hands[side].valid) {
    const hand=hands[side],p=hand.position;
    for(let axis=0;axis<3;axis++) {
      const local=[0,0,0],color=[0,0,0];local[axis]=.09;color[axis]=1;
      const d=rotate(hand.quaternion,local);
      line(p,[p[0]+d[0],p[1]+d[1],p[2]+d[2]],color);
    }
  }
  if(recoveryRay && recoveryTicket()) {
    const {origin,direction}=recoveryRay;
    line(origin,origin.map((v,i)=>v+1.5*direction[i]),recoveryHover?[1,.8,.3]:[.65,.84,1]);
  }
  const layer=session.renderState.baseLayer;
  gl.bindFramebuffer(gl.FRAMEBUFFER,layer.framebuffer);gl.clearColor(...presentation.clear);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  gl.useProgram(program);gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(vertices),gl.DYNAMIC_DRAW);
  gl.enableVertexAttribArray(locPosition);gl.vertexAttribPointer(locPosition,3,gl.FLOAT,false,24,0);
  gl.enableVertexAttribArray(locColor);gl.vertexAttribPointer(locColor,3,gl.FLOAT,false,24,12);
  for(const view of viewer.views) {
    const viewport=layer.getViewport(view);gl.viewport(viewport.x,viewport.y,viewport.width,viewport.height);
    gl.uniformMatrix4fv(locMatrix,false,multiply(view.projectionMatrix,view.transform.inverse.matrix));
    gl.drawArrays(gl.LINES,0,vertices.length/6);
  }
  paintHud(time);
  const viewerP=viewer.transform.position,viewerQ=viewer.transform.orientation;
  const card=viewMode==='immersive-ar'?passthroughHud:simulationHud;
  const quad=[];
  for(const [x,y,u,v] of [[-1,-1,0,1],[1,-1,1,1],[-1,1,0,0],[-1,1,0,0],[1,-1,1,1],[1,1,1,0]]) {
    const d=rotate([viewerQ.x,viewerQ.y,viewerQ.z,viewerQ.w],
      [x*card.halfWidth,y*card.halfHeight+card.offsetY,-card.depth]);
    quad.push(viewerP.x+d[0],viewerP.y+d[1],viewerP.z+d[2],u,v);
  }
  gl.disableVertexAttribArray(locPosition);gl.disableVertexAttribArray(locColor);
  gl.useProgram(hudProgram);gl.bindBuffer(gl.ARRAY_BUFFER,hudBuffer);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(quad),gl.DYNAMIC_DRAW);
  gl.enableVertexAttribArray(hudPosition);gl.vertexAttribPointer(hudPosition,3,gl.FLOAT,false,20,0);
  gl.enableVertexAttribArray(hudUV);gl.vertexAttribPointer(hudUV,2,gl.FLOAT,false,20,12);
  gl.activeTexture(gl.TEXTURE0);gl.bindTexture(gl.TEXTURE_2D,hudTexture);gl.uniform1i(gl.getUniformLocation(hudProgram,'card'),0);
  for(const view of viewer.views) {
    const viewport=layer.getViewport(view);gl.viewport(viewport.x,viewport.y,viewport.width,viewport.height);
    gl.uniformMatrix4fv(hudMatrix,false,multiply(view.projectionMatrix,view.transform.inverse.matrix));gl.drawArrays(gl.TRIANGLES,0,6);
  }
  gl.disableVertexAttribArray(hudPosition);gl.disableVertexAttribArray(hudUV);
}
function onFrame(time,frame) {
  if(!session)return;
  session.requestAnimationFrame(onFrame);
  const viewer=frame.getViewerPose(reference),hands={};
  let recoveryRay=null;
  if(session.visibilityState==='visible')for(const source of session.inputSources) {
    if(continuousFollow && (source.hand || !source.profiles.includes('meta-quest-touch-plus'))) continue;
    if((source.handedness==='left'||source.handedness==='right') && source.gripSpace && source.gamepad) {
      const data=poseData(frame.getPose(source.gripSpace,reference)),gamepad=source.gamepad;
      Object.assign(data,{mapping:gamepad.mapping,profiles:Array.from(source.profiles),
        buttons:Array.from(gamepad.buttons,b=>({pressed:b.pressed,touched:b.touched,value:b.value})),axes:Array.from(gamepad.axes)});
      hands[source.handedness]=data;
      if(recoveryTicket() && source.handedness==='right' && data.valid) {
        const ray=poseData(frame.getPose(source.targetRaySpace,reference));
        if(ray.valid)recoveryRay={origin:ray.position,direction:rotate(ray.quaternion,[0,0,-1])};
      }
    }
  }
  rightControllerTracked = hands.right?.valid === true;
  recoveryInput(viewer,hands,recoveryRay,time);
  if(socket.readyState===WebSocket.OPEN && socket.bufferedAmount<65536 && time-lastSend>=15) {
    lastSend=time;
    socket.send(JSON.stringify({source:'quest_webxr',session_id:sessionId,reference_id:referenceId,seq:seq++,client_ms:time,
    client_build:QuestView.build,right_j1_trial:rightJ1Trial ? trialToken : undefined,
    recover_tracking:pendingRecovery?.ticket,
    presentation:{mode:viewMode,environment_blend_mode:session.environmentBlendMode,
      draw_simulation:QuestView.settings(viewMode).drawSimulation,context_alpha:gl.getContextAttributes().alpha},
    visibility:session.visibilityState,hands:hands,head:poseData(viewer)}));
  }
  if(viewer)render(frame,viewer,hands,time,recoveryRay);
}
button.onclick=async function() {
  if(session){await session.end();return;}
  try {
    startupError='';
    viewMode=viewSelect.value;
    session=await navigator.xr.requestSession(viewMode,{optionalFeatures:['local-floor']});
    QuestView.validateBlend(viewMode,session.environmentBlendMode);
    viewSelect.disabled=true;
    sessionId=crypto.randomUUID();seq=0;referenceId=0;placement=null;
    lastHudUpdate=-Infinity;
    lastHudText='';
    triggerDown=false;recoveryHover=false;pendingRecovery=null;
    for(const side of ['left','right'])hapticState[side]=QuestStatus.hapticFlags(null);
    event('xr_session_started',{build:QuestView.build,mode:viewMode,environmentBlendMode:session.environmentBlendMode});
    await gl.makeXRCompatible();
    session.updateRenderState({baseLayer:new XRWebGLLayer(session,gl,{alpha:true})});
    try {reference=await session.requestReferenceSpace('local-floor');}
    catch(_) {reference=await session.requestReferenceSpace('local');}
    reference.addEventListener('reset',function(){referenceId++;placement=null;event('reference_reset',{});});
    session.addEventListener('end',function(){release();session=null;placement=null;viewSelect.disabled=false;updateEnterButton();event('xr_session_ended',{});});
    session.addEventListener('inputsourceschange',function(){event('input_sources_changed',Array.from(session.inputSources,s=>({hand:s.handedness,profiles:s.profiles,mapping:s.gamepad?s.gamepad.mapping:null})));});
    session.addEventListener('visibilitychange',function(){event('visibility',session.visibilityState);if(session.visibilityState!=='visible')release();});
    button.textContent='退出'+(viewMode==='immersive-ar'?'透视':'VR');session.requestAnimationFrame(onFrame);
  }catch(error){startupError=error.name+': '+error.message;status.textContent=startupError;event('xr_start_error',{name:error.name,message:error.message});if(session){await session.end();session=null;}viewSelect.disabled=false;updateEnterButton();}
};
function updateEnterButton() {
  viewMode=viewSelect.value;
  button.disabled=!supportedModes[viewMode]||!gl;
  button.textContent=supportedModes[viewMode]?(viewMode==='immersive-ar'?'进入真实环境透视':'进入虚拟模型调试'):'此浏览器不支持所选模式';
}
viewSelect.addEventListener('change',updateEnterButton);
(async function(){
  for(const mode of Object.keys(supportedModes))supportedModes[mode]=Boolean(navigator.xr && await navigator.xr.isSessionSupported(mode).catch(()=>false));
  event('page_ready',{build:QuestView.build,secureContext:window.isSecureContext,webxr:!!navigator.xr,
    immersiveAR:supportedModes['immersive-ar'],immersiveVR:supportedModes['immersive-vr'],webgl:!!gl});
  updateEnterButton();
})();
