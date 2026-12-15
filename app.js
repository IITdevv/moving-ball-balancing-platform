(() => {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const scene = $('scene'), ctx = scene.getContext('2d');
  const plot = $('plot'), pctx = plot.getContext('2d');
  const C = { g:9.81, gamma:5/7, radius:.0125, half:.1, rim:.0875, tau:.04, rate:8, tilt:.2618,
    Ts:.02, dt:1/240, amax:2, jmax:20, vmax:.5, travel:.22, kx:3.068585822391725, kv:1.1191487143791599,
    kfPos:.386565262385225, kfVel:4.699324478489761, noise:.001 };
  const S = {x:0,y:0,vx:0,vy:0,a:0,b:0,ac:0,vc:0,xc:0,est:[0,0,0,0],lastU:[0,0],lastAc:0,
    elapsed:0,controlAccum:0,plotAccum:0,command:0,impulses:[],samples:[],paused:false,shuttle:false,braking:false,
    rng:90210,latestNoise:[0,0],failed:false,aCmdLog:0};
  let lastFrame=performance.now(), anim;

  function random(){ S.rng ^= S.rng << 13; S.rng ^= S.rng >>> 17; S.rng ^= S.rng << 5; return (S.rng>>>0)/4294967296; }
  function normal(){ return Math.sqrt(-2*Math.log(Math.max(1e-9,random())))*Math.cos(2*Math.PI*random()); }
  function clamp(x,a,b){return Math.max(a,Math.min(b,x));}
  function resize(canvas,context){const r=canvas.getBoundingClientRect(),d=Math.min(devicePixelRatio||1,2);if(canvas.width!==Math.round(r.width*d)||canvas.height!==Math.round(r.height*d)){canvas.width=Math.round(r.width*d);canvas.height=Math.round(r.height*d);}context.setTransform(d,0,0,d,0,0);return {w:r.width,h:r.height};}

  function shuttleCommand(t){
    const one=(tt,from,to,T)=>{const u=clamp(tt/T,0,1);return (to-from)*(60*u-180*u*u+120*u*u*u)/(T*T);};
    if(t<1.4)return one(t,0,.14,1.4);
    if(t<1.65)return 0;
    if(t<3.05)return one(t-1.65,.14,0,1.4);
    if(t<3.4)return 0;
    if(t<4.8)return one(t-3.4,0,-.14,1.4);
    if(t<5.05)return 0;
    if(t<6.45)return one(t-5.05,-.14,0,1.4);
    return 0;
  }
  function desiredAcceleration(){
    if(S.braking){
      const direction=Math.sign(S.vc||S.ac);
      if(!direction){S.braking=false;return 0;}
      const rampOutDv=S.ac*S.vc<0?S.ac*S.ac/(2*C.jmax):0;
      if(S.ac*S.vc<0 && Math.abs(S.vc)<=rampOutDv+.004){S.braking=false;return 0;}
      return -direction*C.amax;
    }
    if(S.shuttle)return shuttleCommand(S.elapsed);
    return S.command;
  }
  function carriageStep(h){
    let wanted=clamp(desiredAcceleration(),-C.amax,C.amax);
    const outward=Math.sign(S.xc||S.vc||1);
    const dstop=S.vc*S.vc/(2*C.amax)+Math.abs(S.vc)*C.amax/(2*C.jmax);
    if(Math.abs(S.xc)>=C.travel-.004 && S.xc*wanted>0) wanted=-Math.sign(S.xc)*C.amax;
    if(Math.abs(S.xc)+dstop>=C.travel-.004 && S.vc*outward>0) wanted=-outward*C.amax;
    if(Math.abs(S.vc)>=C.vmax-.005 && S.vc*wanted>0) wanted=0;
    S.aCmdLog=wanted;
    const old=S.ac, maxDelta=C.jmax*h;
    S.ac += clamp(wanted-S.ac,-maxDelta,maxDelta);
    S.ac=clamp(S.ac,-C.amax,C.amax);
    const nextV=S.vc+(old+S.ac)*h/2;
    const nextX=S.xc+S.vc*h+(2*old+S.ac)*h*h/6;
    if(Math.abs(nextV)>C.vmax && nextV*S.vc>0){S.vc=Math.sign(nextV)*C.vmax;S.ac=0;}
    else S.vc=nextV;
    if(Math.abs(nextX)>=C.travel){S.xc=Math.sign(nextX)*C.travel; if(S.vc*Math.sign(nextX)>0)S.vc=0;S.ac=0;}
    else S.xc=nextX;
  }
  function servoRate(theta,cmd){return clamp((clamp(cmd,-C.tilt,C.tilt)-theta)/C.tau,-C.rate,C.rate);}
  function ballAccel(x,y,vx,vy,a,b,ac){
    return [C.gamma*(C.g*Math.sin(a)-ac*Math.cos(a)), C.gamma*(C.g*Math.cos(a)*Math.sin(b)+ac*Math.sin(a)*Math.sin(b))];
  }
  function rkStep(h){
    const r1=ballAccel(S.x,S.y,S.vx,S.vy,S.a,S.b,S.ac),ad1=servoRate(S.a,S.targetA),bd1=servoRate(S.b,S.targetB);
    const r2=ballAccel(S.x+h*S.vx/2,S.y+h*S.vy/2,S.vx+h*r1[0]/2,S.vy+h*r1[1]/2,S.a+h*ad1/2,S.b+h*bd1/2,S.ac),ad2=servoRate(S.a+h*ad1/2,S.targetA),bd2=servoRate(S.b+h*bd1/2,S.targetB);
    const r3=ballAccel(S.x+h*S.vx/2,S.y+h*S.vy/2,S.vx+h*r2[0]/2,S.vy+h*r2[1]/2,S.a+h*ad2/2,S.b+h*bd2/2,S.ac),ad3=servoRate(S.a+h*ad2/2,S.targetA),bd3=servoRate(S.b+h*bd2/2,S.targetB);
    const r4=ballAccel(S.x+h*S.vx,S.y+h*S.vy,S.vx+h*r3[0],S.vy+h*r3[1],S.a+h*ad3,S.b+h*bd3,S.ac),ad4=servoRate(S.a+h*ad3,S.targetA),bd4=servoRate(S.b+h*bd3,S.targetB);
    S.x+=h*S.vx+h*h*(r1[0]+r2[0]+r3[0])/6; S.y+=h*S.vy+h*h*(r1[1]+r2[1]+r3[1])/6;
    S.vx+=h*(r1[0]+2*r2[0]+2*r3[0]+r4[0])/6; S.vy+=h*(r1[1]+2*r2[1]+2*r3[1]+r4[1])/6;
    S.a+=h*(ad1+2*ad2+2*ad3+ad4)/6; S.b+=h*(bd1+2*bd2+2*bd3+bd4)/6;
    for(const impulse of S.impulses){if(!impulse.done&&S.elapsed>=impulse.at){if(impulse.axis==='x')S.vx+=impulse.amount;else S.vy+=impulse.amount;impulse.done=true;}}
  }
  function controlTick(){
    S.latestNoise=[normal()*C.noise,normal()*C.noise];
    const meas=[S.x+S.latestNoise[0],S.y+S.latestNoise[1]];
    if(!S.initialized){S.est=[meas[0],meas[1],0,0];S.initialized=true;}
    else {
      const xp=S.est[0]+C.Ts*S.est[2]+.5*C.gamma*C.g*C.Ts*C.Ts*S.lastU[0]-.5*C.gamma*S.lastAc*C.Ts*C.Ts;
      const yp=S.est[1]+C.Ts*S.est[3]+.5*C.gamma*C.g*C.Ts*C.Ts*S.lastU[1];
      const vxp=S.est[2]+C.gamma*C.g*C.Ts*S.lastU[0]-C.gamma*S.lastAc*C.Ts;
      const vyp=S.est[3]+C.gamma*C.g*C.Ts*S.lastU[1];
      S.est=[xp+C.kfPos*(meas[0]-xp),yp+C.kfPos*(meas[1]-yp),vxp+C.kfVel*(meas[0]-xp),vyp+C.kfVel*(meas[1]-yp)];
    }
    let u=[0,0];
    const mode=$('controller').value;
    if($('autoBalance').checked){
      u=[-(C.kx*S.est[0]+C.kv*S.est[2]),-(C.kx*S.est[1]+C.kv*S.est[3])];
      if(mode==='ff')u[0]+=Math.atan(S.ac/C.g);
      u=u.map(v=>clamp(v,-C.tilt,C.tilt));
    }
    S.targetA=u[0];S.targetB=u[1];S.lastU=u;S.lastAc=S.ac;
  }
  function simulate(h){
    carriageStep(h);
    S.controlAccum+=h;
    if(S.controlAccum>=C.Ts-1e-9){S.controlAccum-=C.Ts;controlTick();}
    rkStep(h); S.elapsed+=h;
    if(S.plotAccum>=.04){S.plotAccum=0;S.samples.push({t:S.elapsed,x:S.x,y:S.y,a:S.a,b:S.b,xc:S.xc,ac:S.ac,acCmd:S.aCmdLog});if(S.samples.length>800)S.samples.shift();}
    S.plotAccum+=h;
    if(Math.abs(S.x)>=C.rim||Math.abs(S.y)>=C.rim){S.failed=true;S.paused=true;$('event').textContent='Ball reached the modeled tray-edge limit. Reset to run another trial.';$('event').classList.add('alert');$('runLabel').textContent='EDGE LIMIT';$('runDot').classList.add('paused');}
  }

  function project(x,y,z,w,h){const scale=Math.min(w/0.47,h/0.34);return [w*.50+scale*(x-.52*y),h*.54+scale*(.21*x+.21*y-z)];}
  function rotation(a,b,v){const [x,y,z]=v,cb=Math.cos(b),sb=Math.sin(b),ca=Math.cos(a),sa=Math.sin(a);const y1=cb*y+sb*z,z1=-sb*y+cb*z;return [ca*x+sa*z1,y1,-sa*x+ca*z1];}
  function path(points,fill,stroke,line=1){ctx.beginPath();points.forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p));ctx.closePath();if(fill){ctx.fillStyle=fill;ctx.fill();}if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=line;ctx.stroke();}}
  function drawScene(){
    const {w,h}=resize(scene,ctx);ctx.clearRect(0,0,w,h);ctx.save();
    const floor=project(0,0,0,w,h), railL=project(-.34,0,.015,w,h),railR=project(.34,0,.015,w,h),railL2=project(-.34,.07,.015,w,h),railR2=project(.34,.07,.015,w,h);
    ctx.strokeStyle='#586c75';ctx.lineWidth=5;ctx.beginPath();ctx.moveTo(...railL);ctx.lineTo(...railR);ctx.moveTo(...railL2);ctx.lineTo(...railR2);ctx.stroke();
    for(let i=0;i<13;i++){const x=-.30+i*.05;const p=project(x,.035,0,w,h);ctx.fillStyle='#42555e';ctx.beginPath();ctx.arc(p[0],p[1]+5,2.5,0,Math.PI*2);ctx.fill();}
    const base=project(S.xc,0,.04,w,h);ctx.fillStyle='#344751';ctx.strokeStyle='#70838a';ctx.lineWidth=1;ctx.fillRect(base[0]-42,base[1]-6,84,21);ctx.strokeRect(base[0]-42,base[1]-6,84,21);
    const pivot=[S.xc,0,.15], corners=[[-.1,-.1,0],[.1,-.1,0],[.1,.1,0],[-.1,.1,0]].map(v=>{const q=rotation(S.a,S.b,v);return project(pivot[0]+q[0],pivot[1]+q[1],pivot[2]+q[2],w,h);});
    // Servo-driven push rods (red/orange) visibly create the two plate tilts; the center is a passive pivot.
    const motorA=project(S.xc-.066,-.04,.063,w,h),motorB=project(S.xc+.066,-.04,.063,w,h);
    [motorA,motorB].forEach((m,i)=>{ctx.fillStyle='#d65e5e';ctx.beginPath();ctx.roundRect(m[0]-11,m[1]-5,22,13,3);ctx.fill();ctx.fillStyle='#f5a46a';ctx.beginPath();ctx.arc(m[0],m[1],3,0,Math.PI*2);ctx.fill();const tip=project(pivot[0]+rotation(S.a,S.b,i===0?[-.085,0,0]:[0,.085,0])[0],pivot[1]+rotation(S.a,S.b,i===0?[-.085,0,0]:[0,.085,0])[1],pivot[2]+rotation(S.a,S.b,i===0?[-.085,0,0]:[0,.085,0])[2],w,h);ctx.strokeStyle='#f07878';ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(m[0],m[1]+2);ctx.lineTo(tip[0],tip[1]);ctx.stroke();});
    const center=project(...pivot,w,h);ctx.strokeStyle='#d2dedc';ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(center[0],center[1]-12);ctx.lineTo(center[0],center[1]+10);ctx.moveTo(center[0]-8,center[1]);ctx.lineTo(center[0]+8,center[1]);ctx.stroke();ctx.fillStyle='#dce6e4';ctx.beginPath();ctx.arc(center[0],center[1],4,0,Math.PI*2);ctx.fill();
    const order=[0,1,2,3],platePts=order.map(i=>corners[i]);path(platePts,'rgba(72,137,169,.38)','#83c1d2',2);
    // Inner usable rim line.
    const rimCorners=[[-C.rim,-C.rim,0],[C.rim,-C.rim,0],[C.rim,C.rim,0],[-C.rim,C.rim,0]].map(v=>{const q=rotation(S.a,S.b,v);return project(pivot[0]+q[0],pivot[1]+q[1],pivot[2]+q[2]+.001,w,h);});path(rimCorners,null,'rgba(218,231,226,.48)',1);
    const ballLocal=rotation(S.a,S.b,[S.x,S.y,C.radius]);const bp=project(pivot[0]+ballLocal[0],pivot[1]+ballLocal[1],pivot[2]+ballLocal[2],w,h);const rr=Math.max(5,Math.min(12,w*.022));ctx.shadowColor='#ffbe6b88';ctx.shadowBlur=15;const grd=ctx.createRadialGradient(bp[0]-rr*.35,bp[1]-rr*.4,1,bp[0],bp[1],rr);grd.addColorStop(0,'#ffe2ad');grd.addColorStop(.48,'#ffbe6b');grd.addColorStop(1,'#bd703d');ctx.fillStyle=grd;ctx.beginPath();ctx.arc(bp[0],bp[1],rr,0,Math.PI*2);ctx.fill();ctx.shadowBlur=0;
    ctx.fillStyle='#cbd8d8';ctx.font='10px ui-monospace,monospace';ctx.fillText('PASSIVE GIMBAL',center[0]+10,center[1]+23);ctx.fillStyle='#f08c7b';ctx.fillText('MOTOR SUPPORTS',base[0]-49,base[1]+34);
    ctx.restore();
  }
  function drawPlot(){
    const {w,h}=resize(plot,pctx);pctx.clearRect(0,0,w,h);
    const left=52,right=10,top=7,bottom=17,gap=8,rows=4,rowH=(h-top-bottom-gap*(rows-1))/rows,iw=w-left-right;
    const t0=Math.max(0,S.elapsed-8),t1=Math.max(8,S.elapsed),span=Math.max(8,t1-t0),pts=S.samples.filter(s=>s.t>=t0);
    const groups=[
      {label:'BALL · mm',range:90,series:[['x','#69d1c5',s=>s.x*1000],['y','#ffbe6b',s=>s.y*1000]],limit:C.rim*1000,unit:'mm'},
      {label:'TRAY · deg',range:17,series:[['α','#69d1c5',s=>s.a*180/Math.PI],['β','#ffbe6b',s=>s.b*180/Math.PI]],limit:15,unit:'°'},
      {label:'CART · m',range:.24,series:[['x_c','#69d1c5',s=>s.xc]],limit:C.travel,unit:'m'},
      {label:'ACC · m/s²',range:2.2,series:[['actual','#69d1c5',s=>s.ac],['command','#ffbe6b',s=>s.acCmd]],limit:C.amax,unit:'m/s²'}
    ];
    groups.forEach((g,index)=>{
      const y0=top+index*(rowH+gap),mid=y0+rowH/2;
      pctx.fillStyle='#aab9bc';pctx.font='9px ui-monospace,monospace';pctx.fillText(g.label,2,y0+10);
      pctx.strokeStyle='#344751';pctx.lineWidth=1;pctx.beginPath();pctx.moveTo(left,y0);pctx.lineTo(w-right,y0);pctx.lineTo(w-right,y0+rowH);pctx.lineTo(left,y0+rowH);pctx.stroke();
      pctx.strokeStyle='#42545d';pctx.setLineDash([2,4]);pctx.beginPath();pctx.moveTo(left,mid);pctx.lineTo(w-right,mid);pctx.stroke();pctx.setLineDash([]);
      const limitY1=mid-rowH*(g.limit/g.range)/2,limitY2=mid+rowH*(g.limit/g.range)/2;
      pctx.strokeStyle='#f0787866';pctx.setLineDash([3,3]);pctx.beginPath();pctx.moveTo(left,limitY1);pctx.lineTo(w-right,limitY1);pctx.moveTo(left,limitY2);pctx.lineTo(w-right,limitY2);pctx.stroke();pctx.setLineDash([]);
      pctx.fillStyle='#81949a';pctx.font='8px ui-monospace,monospace';pctx.fillText(g.range.toFixed(g.range<1?2:0),left-35,y0+8);pctx.fillText((-g.range).toFixed(g.range<1?2:0),left-35,y0+rowH-1);
      for(const [name,color,value] of g.series){
        pctx.strokeStyle=color;pctx.lineWidth=1.5;pctx.beginPath();
        pts.forEach((s,i)=>{const px=left+(s.t-t0)/span*iw,py=mid-value(s)/g.range*(rowH/2);i?pctx.lineTo(px,py):pctx.moveTo(px,py);});pctx.stroke();
      }
    });
    pctx.fillStyle='#84969c';pctx.font='8px ui-monospace,monospace';pctx.fillText(`${t0.toFixed(1)} s`,left,h-3);pctx.fillText(`${t1.toFixed(1)} s`,w-right-31,h-3);
  }
  function updateReadouts(){
    $('readX').innerHTML=`${(S.x*1000).toFixed(1)} <small>mm</small>`;$('readY').innerHTML=`${(S.y*1000).toFixed(1)} <small>mm</small>`;
    $('readTilt').innerHTML=`${(S.a*180/Math.PI).toFixed(2)}° <small>/ ${(S.b*180/Math.PI).toFixed(2)}°</small>`;$('readCart').innerHTML=`${S.xc.toFixed(3)} <small>m</small> · ${S.vc.toFixed(2)} <small>m/s</small>`;
    $('actualAccel').textContent=`Actual belt acceleration: ${S.ac.toFixed(2)} m/s² (command ${S.aCmdLog.toFixed(2)}).`;
  }
  function frame(now){const elapsed=Math.min(.05,(now-lastFrame)/1000);lastFrame=now;if(!S.paused&&!S.failed){let remain=elapsed;while(remain>0){const h=Math.min(C.dt,remain);simulate(h);remain-=h;}}drawScene();drawPlot();updateReadouts();anim=requestAnimationFrame(frame);}
  function reset(){S.command=0;$('accel').value='0';$('accelOut').textContent='0.00 m/s²';Object.assign(S,{x:0,y:0,vx:0,vy:0,a:0,b:0,ac:0,vc:0,xc:0,est:[0,0,0,0],lastU:[0,0],lastAc:0,elapsed:0,controlAccum:0,plotAccum:0,shuttle:$('scenario').value==='shuttle',braking:false,paused:false,rng:90210,latestNoise:[0,0],failed:false,initialized:false,targetA:0,targetB:0,aCmdLog:0,impulses:[],samples:[{t:0,x:0,y:0,a:0,b:0,xc:0,ac:0,acCmd:0}]});controlTick();$('event').textContent=S.shuttle?'Smooth out-and-back carriage move started.':'Ball starts centered. Choose a motion or apply a disturbance.';$('event').classList.remove('alert');$('runLabel').textContent='RUNNING';$('runDot').classList.remove('paused');$('pause').textContent='Pause';}
  function applyTap(axis){S.impulses.push({axis,amount:.22,at:S.elapsed,done:false});$('event').textContent=`${axis.toUpperCase()}-direction +0.22 m/s ball-velocity impulse applied.`;$('event').classList.add('alert');}
  function applyDisturbance(){
    const kind=$('disturbance').value;
    if(kind==='release'){
      S.x=-.040;S.y=0;S.vx=.20;S.vy=.025;S.est=[S.x,S.y,S.vx,S.vy];S.initialized=true;
      $('event').textContent='Rolling-entry initial condition: ball starts 40 mm from center at 0.20 m/s in +x (not a drop or flight).';
    }else if(kind==='tapx'||kind==='tapy') applyTap(kind==='tapx'?'x':'y');
    else {
      if(Math.abs(S.vc)<.01&&Math.abs(S.ac)<.05){$('event').textContent='Carriage is nearly stationary. Start a manual or shuttle move before applying unexpected braking.';$('event').classList.remove('alert');return;}
      S.shuttle=false;S.command=0;$('scenario').value='manual';$('accel').disabled=false;$('accel').value='0';$('accelOut').textContent='0.00 m/s²';S.braking=true;
      $('event').textContent='Unexpected braking: the carriage acceleration command reverses subject to the modeled jerk and acceleration limits.';$('event').classList.add('alert');
    }
  }
  const held=new Set();
  function keyboardDrive(event,down){
    const key=event.key.toLowerCase();if(!['arrowleft','arrowright','a','d'].includes(key))return;
    const target=event.target;if(target instanceof HTMLElement&&(/INPUT|SELECT|BUTTON|TEXTAREA/.test(target.tagName)||target.isContentEditable))return;
    event.preventDefault();if(down)held.add(key);else held.delete(key);
    const right=held.has('arrowright')||held.has('d'),left=held.has('arrowleft')||held.has('a');
    S.shuttle=false;S.braking=false;$('scenario').value='manual';$('accel').disabled=false;
    S.command=right===left?0:(right?1.5:-1.5);$('accel').value=String(S.command);$('accelOut').textContent=`${S.command.toFixed(2)} m/s²`;
  }
  $('scenario').addEventListener('change',()=>{const manual=$('scenario').value==='manual';$('accel').disabled=!manual;if(!manual)reset();else{S.shuttle=false;$('event').textContent='Manual mode. Move the acceleration slider to drive the carriage.';}});
  $('accel').addEventListener('input',()=>{$('accelOut').textContent=`${Number($('accel').value).toFixed(2)} m/s²`;S.command=Number($('accel').value);});
  $('applyDisturbance').addEventListener('click',applyDisturbance);
  $('autoBalance').addEventListener('change',()=>{$('event').textContent=$('autoBalance').checked?'Automatic tray balance enabled.':'Automatic tray balance disabled; the ball will move under gravity and carriage acceleration.';$('event').classList.toggle('alert',!$('autoBalance').checked);});
  window.addEventListener('keydown',event=>keyboardDrive(event,true));window.addEventListener('keyup',event=>keyboardDrive(event,false));window.addEventListener('blur',()=>{held.clear();if($('scenario').value==='manual'){S.command=0;$('accel').value='0';$('accelOut').textContent='0.00 m/s²';}});
  $('pause').addEventListener('click',()=>{S.paused=!S.paused;$('pause').textContent=S.paused?'Resume':'Pause';$('runLabel').textContent=S.paused?'PAUSED':'RUNNING';$('runDot').classList.toggle('paused',S.paused);lastFrame=performance.now();});$('reset').addEventListener('click',reset);
  window.addEventListener('resize',()=>{drawScene();drawPlot();});
  reset();$('accelOut').textContent='0.00 m/s²';anim=requestAnimationFrame(frame);
})();
