const FRAME_LEN=32, HEADER=[0xAA,0x55], TAIL=0xA5;
const state={port:null,reader:null,writer:null,readTask:null,disconnecting:false,buf:new Uint8Array(0),frames:0,crcErrors:0,syncErrors:0,points:[],poses:[],csv:false,csvRows:[]};
const $=id=>document.getElementById(id);
function crc8(a){let c=0;for(const v of a){c^=v;for(let i=0;i<8;i++)c=(c&128)?((c<<1)^7)&255:(c<<1)&255}return c}
function appendLog(s){const el=$('log');el.textContent=(el.textContent==='等待设备应答…'?'':el.textContent)+s+'\n';el.scrollTop=el.scrollHeight}
function setConnected(on){$('dot').classList.toggle('on',on);$('connectionState').textContent=on?'已连接':'未连接';$('connectBtn').textContent=on?'断开串口':'连接串口'}
function concat(a,b){const c=new Uint8Array(a.length+b.length);c.set(a);c.set(b,a.length);return c}
function consume(data){state.buf=concat(state.buf,data);while(state.buf.length){let start=-1;for(let i=0;i<state.buf.length-1;i++)if(state.buf[i]===170&&state.buf[i+1]===85){start=i;break}if(start<0){const nl=Math.max(state.buf.lastIndexOf(10),state.buf.lastIndexOf(13));if(nl>=0){appendLog(new TextDecoder().decode(state.buf.slice(0,nl+1)).trim());state.buf=state.buf.slice(nl+1);continue}if(state.buf[state.buf.length-1]===170) state.buf=state.buf.slice(-1); else state.buf=new Uint8Array(0);return}if(start){const t=new TextDecoder().decode(state.buf.slice(0,start)).trim();if(t)appendLog(t);state.buf=state.buf.slice(start)}if(state.buf.length<FRAME_LEN)return;const f=state.buf.slice(0,FRAME_LEN);if(f[31]!==TAIL){state.syncErrors++;state.buf=state.buf.slice(1);continue}if(crc8(f.slice(2,30))!==f[30]){state.crcErrors++;state.buf=state.buf.slice(1);continue}const dv=new DataView(f.buffer,f.byteOffset,f.byteLength);
// Swap device X/Y into the upper-computer coordinate labels.
const x=dv.getFloat32(6,true),y=dv.getFloat32(2,true),yaw=dv.getFloat32(10,true);
const velX=dv.getFloat32(16,true),velY=dv.getFloat32(12,true),accX=dv.getFloat32(24,true),accY=dv.getFloat32(20,true);
state.buf=state.buf.slice(FRAME_LEN);state.frames++;const p={t:Date.now(),x,y,yaw,velX,velY,accX,accY};state.poses.push(p);state.points.push([x,y]);if(state.points.length>4000)state.points.shift();if(state.csv)state.csvRows.push([new Date(p.t).toISOString(),x,y,yaw,p.velX,p.velY,p.accX,p.accY]);updatePose(p)}}
function updatePose(p){$('xValue').textContent=p.x.toFixed(2);$('yValue').textContent=p.y.toFixed(2);$('yawValue').textContent=p.yaw.toFixed(2);$('needle').style.transform=`rotate(${p.yaw}deg)`;$('frames').textContent=state.frames;$('crcErrors').textContent=state.crcErrors;$('syncErrors').textContent=state.syncErrors;$('points').textContent=state.points.length;draw();if(state.poses.length>1){const dt=(p.t-state.poses[state.poses.length-2].t)/1000;if(dt>0)$('rateValue').textContent=(1/dt).toFixed(1)}}
function draw(){const c=$('plot'),r=c.getBoundingClientRect(),d=devicePixelRatio||1;c.width=r.width*d;c.height=r.height*d;const x=c.getContext('2d');x.scale(d,d);const w=r.width,h=r.height;x.fillStyle='#0b171d';x.fillRect(0,0,w,h);const pts=state.points;if(!pts.length){x.fillStyle='#8ba5ab';x.textAlign='center';x.fillText('等待 AA 55 位姿帧…',w/2,h/2);return}const xs=pts.map(p=>p[0]),ys=pts.map(p=>p[1]),minx=Math.min(...xs),maxx=Math.max(...xs),miny=Math.min(...ys),maxy=Math.max(...ys),span=Math.max(maxx-minx,maxy-miny,100),cx=(maxx+minx)/2,cy=(maxy+miny)/2,s=Math.min((w-80)/span,(h-50)/span),sx=v=>w/2+(v-cx)*s,sy=v=>h/2-(v-cy)*s;x.strokeStyle='#253d47';x.lineWidth=1;x.beginPath();x.moveTo(40,h/2);x.lineTo(w-15,h/2);x.moveTo(w/2,15);x.lineTo(w/2,h-25);x.stroke();x.strokeStyle='#5ee7df';x.lineWidth=2;x.beginPath();pts.forEach((p,i)=>i?x.lineTo(sx(p[0]),sy(p[1])):x.moveTo(sx(p[0]),sy(p[1])));x.stroke();const q=pts[pts.length-1];
const pose=state.poses[state.poses.length-1];
const px=sx(q[0]),py=sy(q[1]);
x.fillStyle='#ffb45d';x.beginPath();x.arc(px,py,5,0,Math.PI*2);x.fill();
// Draw the body frame at the current pose in world coordinates.
if(pose){
  const a=(pose.yaw*Math.PI)/180;
  const speed=Math.hypot(pose.velX,pose.velY);
  const axis=Math.max(24,Math.min(90,24+speed*0.08));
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
}async function send(cmd){if(!cmd)return;if(!state.port?.writable){appendLog('未连接串口');return}try{state.writer=state.port.writable.getWriter();await state.writer.write(new TextEncoder().encode(cmd+'\r\n'));appendLog('> '+cmd)}catch(e){appendLog('发送: '+e.message)}finally{state.writer?.releaseLock();state.writer=null}}
function downloadCsv(){if(!state.csvRows.length){appendLog('没有可导出的数据');return}const body=[['timestamp','global_x_mm','global_y_mm','yaw_deg','body_vx_mms','body_vy_mms','body_ax_mms2','body_ay_mms2'],...state.csvRows].map(r=>r.join(',')).join('\n');const a=document.createElement('a');a.href=URL.createObjectURL(new Blob(['\ufeff'+body],{type:'text/csv'}));a.download='odometry_'+new Date().toISOString().replaceAll(':','-')+'.csv';a.click();URL.revokeObjectURL(a.href)}
$('connectBtn').onclick=connect;$('setTime').onclick=()=>send('SEND_TIME='+$('sendTime').value+'ms');$('statusBtn').onclick=()=>send('STATUS?');$('sendBtn').onclick=()=>send($('command').value.trim());document.querySelectorAll('[data-command]').forEach(b=>b.onclick=()=>{$('command').value=b.dataset.command;send(b.dataset.command)});$('clearBtn').onclick=()=>{state.points=[];state.poses=[];draw()};$('clearLog').onclick=()=>{$('log').textContent=''};$('csvBtn').onclick=()=>{state.csv=!state.csv;$('csvBtn').textContent=state.csv?'停止记录并下载 CSV':'开始记录 CSV';if(!state.csv)downloadCsv()};$('support').textContent='Web Serial '+(('serial' in navigator)?'可用':'不可用');window.addEventListener('resize',draw);draw();








