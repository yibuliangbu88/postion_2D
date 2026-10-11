const PROTOCOL_VERSION=0x02, MESSAGE_TYPE_ODOMETRY=0x01, MESSAGE_TYPE_COMMAND=0x10, MESSAGE_TYPE_ACK=0x11, MESSAGE_TYPE_STATUS=0x12, TAIL=0xA5;
const ODOMETRY_PAYLOAD_LEN=30, COMMAND_PAYLOAD_LEN=7, ACK_PAYLOAD_LEN=8, STATUS_PAYLOAD_LEN=53, FRAME_OVERHEAD=8;
const COMMAND_IDS={COMM_ENABLE:0x01,SEND_TIME:0x03,IMU_TEMP_CTRL:0x04,GET_STATUS:0x05,IMU_CALIB:0x06,IMU_REBOOT:0x07,IMU_SAVE:0x08,MCU_REBOOT:0x09,UART1_TX:0x0A,POSE_TEST:0x0B,RECORD_START:0x0C,RECORD_STOP:0x0D,POS_CLEAR:0x0E,ENC_DIAMETER:0x0F,TOF_MAX_HEIGHT:0x10,PLANE_DETECT:0x11,PLANE_IGNORE:0x12,ENC_CALIB:0x13,ENC_CAL_USE:0x14,DEBUG_TX:0x15};
const COMMAND_NAMES=Object.fromEntries(Object.entries(COMMAND_IDS).map(([name,id])=>[id,name]));
const ACK_NAMES=['OK','INVALID_PARAM','UNSUPPORTED','EXEC_FAIL'];
// Encoder-speed arrow filter and linear mapping settings.
const ENC_ARROW_FILTER_ALPHA=0.08;
const ENC_ARROW_SPEED_MIN_MMS=0.0;
const ENC_ARROW_SPEED_MAX_MMS=1000.0;
const ENC_ARROW_LENGTH_MIN_PX=24.0;
const ENC_ARROW_LENGTH_MAX_PX=90.0;
const ENC_ARROW_MAX_STEP_PX=3.0;
const state={port:null,reader:null,writer:null,readTask:null,disconnecting:false,buf:new Uint8Array(0),frames:0,crcErrors:0,syncErrors:0,droppedFrames:0,lastSequence:null,points:[],poses:[],smoothedEncoderSpeedMms:0,arrowLength:24,csv:false,csvRows:[],commandSequence:0};
const $=id=>document.getElementById(id);
function crc16CcittFalse(data){
  let crc=0xFFFF;
  for(const value of data){
    crc^=value<<8;
    for(let bit=0;bit<8;bit++)crc=(crc&0x8000)?((crc<<1)^0x1021)&0xFFFF:(crc<<1)&0xFFFF;
  }
  return crc;
}
function appendLog(s){const el=$('log');el.textContent=(el.textContent==='等待设备应答…'?'':el.textContent)+s+'\n';el.scrollTop=el.scrollHeight}
function setConnected(on){$('dot').classList.toggle('on',on);$('connectionState').textContent=on?'已连接':'未连接';$('connectBtn').textContent=on?'断开串口':'连接串口'}
function concat(a,b){const c=new Uint8Array(a.length+b.length);c.set(a);c.set(b,a.length);return c}
function clamp(v,lo,hi){return Math.max(lo,Math.min(hi,v))}
function linearMap(v,inMin,inMax,outMin,outMax){const t=clamp((v-inMin)/(inMax-inMin),0,1);return outMin+(outMax-outMin)*t}
function consume(data){
  state.buf=concat(state.buf,data);
  while(state.buf.length){
    let start=-1;
    for(let i=0;i<state.buf.length-1;i++){
      if(state.buf[i]===0xAA&&state.buf[i+1]===0x55){start=i;break}
    }
    if(start<0){
      const nl=Math.max(state.buf.lastIndexOf(10),state.buf.lastIndexOf(13));
      if(nl>=0){
        const text=new TextDecoder().decode(state.buf.slice(0,nl+1)).trim();
        if(text)appendLog(text);
        state.buf=state.buf.slice(nl+1);
        continue;
      }
      state.buf=state.buf[state.buf.length-1]===0xAA?state.buf.slice(-1):new Uint8Array(0);
      return;
    }
    if(start){
      const text=new TextDecoder().decode(state.buf.slice(0,start)).trim();
      if(text)appendLog(text);
      state.buf=state.buf.slice(start);
    }
    if(state.buf.length<5)return;
    if(state.buf[2]!==PROTOCOL_VERSION){state.syncErrors++;state.buf=state.buf.slice(1);continue}
    const payloadLen=state.buf[4];
    const frameLen=payloadLen+FRAME_OVERHEAD;
    if(frameLen<8||frameLen>128){state.syncErrors++;state.buf=state.buf.slice(1);continue}
    if(state.buf.length<frameLen)return;
    const frame=state.buf.slice(0,frameLen);
    if(frame[frameLen-1]!==TAIL){state.syncErrors++;state.buf=state.buf.slice(1);continue}
    const view=new DataView(frame.buffer,frame.byteOffset,frame.byteLength);
    const expectedCrc=view.getUint16(frameLen-3,true);
    if(crc16CcittFalse(frame.slice(2,frameLen-3))!==expectedCrc){state.crcErrors++;state.buf=state.buf.slice(1);continue}
    state.buf=state.buf.slice(frameLen);
    if(frame[3]===MESSAGE_TYPE_ODOMETRY&&payloadLen===ODOMETRY_PAYLOAD_LEN)handleOdometryFrame(frame,view);
    else if(frame[3]===MESSAGE_TYPE_ACK&&payloadLen===ACK_PAYLOAD_LEN)handleAckFrame(view);
    else if(frame[3]===MESSAGE_TYPE_STATUS&&payloadLen===STATUS_PAYLOAD_LEN)handleStatusFrame(view);
    else{state.syncErrors++;appendLog('未知帧 TYPE=0x'+frame[3].toString(16).padStart(2,'0').toUpperCase()+' LEN='+payloadLen)}
  }
}
function handleOdometryFrame(frame,view){
  const sequence=view.getUint16(5,true);
  if(state.lastSequence!==null){
    const expected=(state.lastSequence+1)&0xFFFF;
    if(sequence!==expected)state.droppedFrames+=(sequence-expected+0x10000)&0xFFFF;
  }
  state.lastSequence=sequence;
  // The web coordinate labels intentionally swap the firmware X/Y axes.
  const x=view.getInt32(11,true)/100;
  const y=view.getInt32(7,true)/100;
  const yaw=view.getInt32(15,true)/1000;
  const encBodyVx=view.getInt32(23,true)/1000;
  const encBodyVy=view.getInt32(19,true)/1000;
  const encBodyAx=view.getInt32(31,true)/1000;
  const encBodyAy=view.getInt32(27,true)/1000;
  state.frames++;
  const p={t:Date.now(),sequence,x,y,yaw,velX:encBodyVx,velY:encBodyVy,accX:encBodyAx,accY:encBodyAy};
  state.poses.push(p);
  state.points.push([x,y]);
  if(state.points.length>4000)state.points.shift();
  if(state.csv)state.csvRows.push([new Date(p.t).toISOString(),sequence,x,y,yaw,p.velX,p.velY,p.accX,p.accY]);
  updatePose(p);
}
function handleAckFrame(view){
  const sequence=view.getUint16(5,true),cmd=view.getUint8(7),status=view.getUint8(8),value=view.getUint32(9,true);
  appendLog('< ACK SEQ='+sequence+' CMD='+((COMMAND_NAMES[cmd]||'0x'+cmd.toString(16).padStart(2,'0')).toUpperCase())+' ST='+(ACK_NAMES[status]||status)+' VALUE='+value+(status===3?' (0x'+value.toString(16).padStart(8,'0').toUpperCase()+')':''));
}
function handleStatusFrame(view){
  const status={sequence:view.getUint16(5,true),comm:view.getUint8(7),modeRun:view.getUint8(8),modeBoot:view.getUint8(9),sendCurrent:view.getUint32(10,true),sendBoot:view.getUint32(14,true),imuTempEnable:view.getUint8(18),imuTempCdeg:view.getUint16(19,true),uart1Tx:view.getUint8(21),poseTest:view.getUint8(22),recordTx:view.getUint8(23),debugTx:view.getUint8(24),planeDetect:view.getUint8(25),planeIgnore:view.getUint8(26),encDiameter:view.getUint16(27,true),tofMaxHeight:view.getUint16(29,true),encCalUse:view.getUint8(31),encCalMask:view.getUint8(32),cfgSequence:view.getUint32(33,true),cfgWritable:view.getUint8(37),cfgSaveFail:view.getUint32(38,true),flashStatus:view.getUint32(42,true),flashStatr:view.getUint32(46,true),flashAddr:view.getUint32(50,true),flashReadback:view.getUint32(54,true)};
  if($('cfgSequence'))$('cfgSequence').textContent=status.cfgSequence;
  if($('cfgWritable'))$('cfgWritable').textContent=status.cfgWritable?'YES':'NO';
  if($('cfgSaveFail'))$('cfgSaveFail').textContent=status.cfgSaveFail;
  appendLog('< STATUS SEQ='+status.sequence+' COMM='+status.comm+' UART='+status.modeRun+'/'+status.modeBoot+' SEND='+status.sendCurrent+'/'+status.sendBoot+'ms ENC_D='+status.encDiameter+'mm H_MAX='+status.tofMaxHeight+'mm IMU_TEMP='+status.imuTempEnable+'/'+status.imuTempCdeg+' ENC_CAL='+status.encCalUse+'/'+status.encCalMask+' FLASH='+status.cfgSequence+'/'+status.cfgWritable+' FAIL='+status.cfgSaveFail+' LL='+status.flashStatus.toString(16).padStart(8,'0')+'/'+status.flashStatr.toString(16).padStart(8,'0')+' ADDR=0x'+status.flashAddr.toString(16).padStart(8,'0')+' READ=0x'+status.flashReadback.toString(16).padStart(8,'0'));
}function updatePose(p){
  const rawSpeed=Math.hypot(p.velX,p.velY);
  state.smoothedEncoderSpeedMms+=(rawSpeed-state.smoothedEncoderSpeedMms)*ENC_ARROW_FILTER_ALPHA;
  const targetArrowLength=linearMap(state.smoothedEncoderSpeedMms,ENC_ARROW_SPEED_MIN_MMS,ENC_ARROW_SPEED_MAX_MMS,ENC_ARROW_LENGTH_MIN_PX,ENC_ARROW_LENGTH_MAX_PX);
  const arrowDelta=clamp(targetArrowLength-state.arrowLength,-ENC_ARROW_MAX_STEP_PX,ENC_ARROW_MAX_STEP_PX);
  state.arrowLength+=arrowDelta;
  p.arrowLength=state.arrowLength;
  $('xValue').textContent=p.x.toFixed(2);
  $('yValue').textContent=p.y.toFixed(2);
  $('yawValue').textContent=p.yaw.toFixed(2);
  $('velXValue').textContent=p.velX.toFixed(3);
  $('velYValue').textContent=p.velY.toFixed(3);
  $('accXValue').textContent=p.accX.toFixed(3);
  $('accYValue').textContent=p.accY.toFixed(3);
  $('needle').style.transform=`rotate(${p.yaw}deg)`;
  $('frames').textContent=state.frames;
  $('crcErrors').textContent=state.crcErrors;
  $('syncErrors').textContent=state.syncErrors;
  $('points').textContent=state.points.length;
  draw();
  if(state.poses.length>1){
    const dt=(p.t-state.poses[state.poses.length-2].t)/1000;
    if(dt>0)$('rateValue').textContent=(1/dt).toFixed(1);
  }
}function draw(){const c=$('plot'),r=c.getBoundingClientRect(),d=devicePixelRatio||1;c.width=r.width*d;c.height=r.height*d;const x=c.getContext('2d');x.scale(d,d);const w=r.width,h=r.height;x.fillStyle='#0b171d';x.fillRect(0,0,w,h);const pts=state.points;if(!pts.length){x.fillStyle='#8ba5ab';x.textAlign='center';x.fillText('等待 AA 55 位姿帧…',w/2,h/2);return}const xs=pts.map(p=>p[0]),ys=pts.map(p=>p[1]),minx=Math.min(...xs),maxx=Math.max(...xs),miny=Math.min(...ys),maxy=Math.max(...ys),span=Math.max(maxx-minx,maxy-miny,100),cx=(maxx+minx)/2,cy=(maxy+miny)/2,s=Math.min((w-80)/span,(h-50)/span),sx=v=>w/2+(v-cx)*s,sy=v=>h/2-(v-cy)*s;x.strokeStyle='#253d47';x.lineWidth=1;x.beginPath();x.moveTo(40,h/2);x.lineTo(w-15,h/2);x.moveTo(w/2,15);x.lineTo(w/2,h-25);x.stroke();x.strokeStyle='#5ee7df';x.lineWidth=2;x.beginPath();pts.forEach((p,i)=>i?x.lineTo(sx(p[0]),sy(p[1])):x.moveTo(sx(p[0]),sy(p[1])));x.stroke();const q=pts[pts.length-1];
const pose=state.poses[state.poses.length-1];
const px=sx(q[0]),py=sy(q[1]);
x.fillStyle='#ffb45d';x.beginPath();x.arc(px,py,5,0,Math.PI*2);x.fill();
// Draw the body frame at the current pose in world coordinates.
if(pose){
  const a=(pose.yaw*Math.PI)/180;
  const axis=pose.arrowLength||ENC_ARROW_LENGTH_MIN_PX;
  const drawAxis=(angle,color,label)=>{
    const ex=px+Math.cos(angle)*axis;
    const ey=py-Math.sin(angle)*axis;
    x.strokeStyle=color;x.fillStyle=color;x.lineWidth=3;
    x.beginPath();x.moveTo(px,py);x.lineTo(ex,ey);x.stroke();
    const head=8,left=angle+Math.PI*0.82,right=angle-Math.PI*0.82;
    x.beginPath();x.moveTo(ex,ey);x.lineTo(ex+Math.cos(left)*head,ey-Math.sin(left)*head);x.lineTo(ex+Math.cos(right)*head,ey-Math.sin(right)*head);x.closePath();x.fill();
    x.font='700 12px Segoe UI, sans-serif';x.fillText(label,ex+8,ey-6);
  };
  drawAxis(a,'#ffb45d','+X');
  drawAxis(a+Math.PI/2,'#b9ef68','+Y');
}
$('rangeText').textContent=`range ${span.toFixed(0)} mm`}async function disconnect(){
  if(state.disconnecting)return;
  const port=state.port;
  if(!port){setConnected(false);return}
  state.disconnecting=true;
  try{
    if(state.reader){
      try{await state.reader.cancel()}catch(e){}
    }
    if(state.readTask){
      try{await state.readTask}catch(e){}
    }
    if(state.writer){
      try{state.writer.releaseLock()}catch(e){}
      state.writer=null;
    }
    await port.close();
  }catch(e){
    appendLog('断开: '+e.message);
  }finally{
    if(state.port===port)state.port=null;
    state.reader=null;
    state.readTask=null;
    state.disconnecting=false;
    setConnected(false);
  }
}
async function connect(){
  if(!('serial' in navigator)){appendLog('当前浏览器不支持 Web Serial，请使用 Chrome/Edge');return}
  if(state.port||state.disconnecting){if(state.port)await disconnect();return}
  try{
    const port=await navigator.serial.requestPort();
    await port.open({baudRate:Number($('baud').value),dataBits:8,stopBits:1,parity:'none',bufferSize:4096});
    state.port=port;
    setConnected(true);
    state.readTask=readLoop(port);
  }catch(e){
    appendLog('串口: '+e.message);
    state.port=null;
    setConnected(false);
  }
}
async function readLoop(port){
  const reader=port.readable.getReader();
  state.reader=reader;
  try{
    while(!state.disconnecting && state.port===port){
      const {value,done}=await reader.read();
      if(done)break;
      if(value)consume(value);
    }
  }catch(e){
    if(!state.disconnecting)appendLog('读取: '+e.message);
  }finally{
    try{reader.releaseLock()}catch(e){}
    if(state.reader===reader)state.reader=null;
  }
}
function buildCommandFrame(commandId,value){
  const frame=new Uint8Array(COMMAND_PAYLOAD_LEN+FRAME_OVERHEAD);
  const view=new DataView(frame.buffer);
  state.commandSequence=(state.commandSequence+1)&0xFFFF;
  frame[0]=0xAA;frame[1]=0x55;frame[2]=PROTOCOL_VERSION;frame[3]=MESSAGE_TYPE_COMMAND;frame[4]=COMMAND_PAYLOAD_LEN;
  view.setUint16(5,state.commandSequence,true);frame[7]=commandId;view.setUint32(8,value>>>0,true);
  view.setUint16(12,crc16CcittFalse(frame.slice(2,12)),true);frame[14]=TAIL;
  return frame;
}
function bytesToHex(bytes){return Array.from(bytes,b=>b.toString(16).padStart(2,'0').toUpperCase()).join(' ')}
function parseRawHex(input){
  const s=input.trim().replace(/^HEX[:=]?/i,'').trim();
  if(!/^(?:[0-9A-Fa-f]{2}[ ,:-]*)+$/.test(s))return null;
  const pairs=s.match(/[0-9A-Fa-f]{2}/g);
  return pairs?new Uint8Array(pairs.map(x=>parseInt(x,16))):null;
}
function validateCommandFrame(frame){
  if(!frame||frame.length!==COMMAND_PAYLOAD_LEN+FRAME_OVERHEAD)return '命令帧长度必须为 15 字节';
  if(frame[0]!==0xAA||frame[1]!==0x55)return '帧头必须为 AA 55';
  if(frame[2]!==PROTOCOL_VERSION)return '协议版本必须为 02';
  if(frame[3]!==MESSAGE_TYPE_COMMAND)return '消息类型必须为 10';
  if(frame[4]!==COMMAND_PAYLOAD_LEN)return '载荷长度必须为 07';
  if(frame[14]!==TAIL)return '帧尾必须为 A5';
  const view=new DataView(frame.buffer,frame.byteOffset,frame.byteLength);
  if(view.getUint16(12,true)!==crc16CcittFalse(frame.slice(2,12)))return 'CRC16 校验错误';
  return '';
}
async function writeBinaryFrame(frame,label){
  if(!state.port?.writable){appendLog('未连接串口');return}
  try{
    state.writer=state.port.writable.getWriter();
    await state.writer.write(frame);
    appendLog('> '+label+' | '+bytesToHex(frame));
  }catch(e){appendLog('发送: '+e.message)}finally{state.writer?.releaseLock();state.writer=null}
}
async function sendCommand(commandId,value,label){
  await writeBinaryFrame(buildCommandFrame(commandId,value),label||COMMAND_NAMES[commandId]||'COMMAND');
}
async function sendRawHex(input){
  const frame=parseRawHex(input);
  if(!frame){appendLog('请输入完整 HEX 帧，例如 AA 55 02 10 ... A5');return}
  const error=validateCommandFrame(frame);
  if(error){appendLog('HEX 命令无效: '+error);return}
  await writeBinaryFrame(frame,'RAW HEX');
}
function downloadCsv(){if(!state.csvRows.length){appendLog('没有可导出的数据');return}const body=[['timestamp','sequence','global_x_mm','global_y_mm','yaw_deg','encoder_body_vx_mms','encoder_body_vy_mms','encoder_body_ax_mms2','encoder_body_ay_mms2'],...state.csvRows].map(r=>r.join(',')).join('\n');const a=document.createElement('a');a.href=URL.createObjectURL(new Blob(['\ufeff'+body],{type:'text/csv'}));a.download='odometry_'+new Date().toISOString().replaceAll(':','-')+'.csv';a.click();URL.revokeObjectURL(a.href)}
$('connectBtn').onclick=connect;
$('setTime').onclick=()=>{const value=Number($('sendTime').value);if(!Number.isInteger(value)||value<1){appendLog('发送周期必须为正整数');return}sendCommand(COMMAND_IDS.SEND_TIME,value,'SEND_TIME '+value+' ms')};
$('statusBtn').onclick=()=>sendCommand(COMMAND_IDS.GET_STATUS,0,'GET_STATUS');
$('sendBtn').onclick=()=>sendRawHex($('command').value);
document.querySelectorAll('[data-cmd]').forEach(b=>b.onclick=()=>sendCommand(Number(b.dataset.cmd),Number(b.dataset.value||0),b.dataset.label||b.textContent.trim()));
$('clearBtn').onclick=()=>{state.points=[];state.poses=[];draw()};
$('clearLog').onclick=()=>{$('log').textContent=''};
$('csvBtn').onclick=()=>{state.csv=!state.csv;$('csvBtn').textContent=state.csv?'停止记录并下载 CSV':'开始记录 CSV';if(!state.csv)downloadCsv()};
$('support').textContent='Web Serial '+(('serial' in navigator)?'可用':'不可用');
window.addEventListener('resize',draw);
draw();
