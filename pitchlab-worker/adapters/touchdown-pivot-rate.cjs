'use strict';
// Independent artificial rigid sole segment with heel/toe floor pivot.
// No game source, human motion, measured force, or anatomy is used.
const dt=1/480,CAP=350,EPS=1e-6;
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),norm=a=>Math.hypot(...a);
const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
const wrap=x=>Math.atan2(Math.sin(x),Math.cos(x));
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function localWorld(yaw,pitch,[x,y,z]){
 const b=x*Math.cos(pitch)-z*Math.sin(pitch);
 return [b*Math.cos(yaw)-y*Math.sin(yaw),b*Math.sin(yaw)+y*Math.cos(yaw),x*Math.sin(pitch)+z*Math.cos(pitch)];
}
function point(s,r){return add(s.p,localWorld(s.yaw,s.pitch,r));}
function pivotFor(theta,heel,toe){return theta>=0?-heel:toe;}
function rotateSegment(s,pitch,pivot){
 const r=[pivot,0,0],anchor=point(s,r),next={...s,pitch};
 next.p=sub(anchor,localWorld(s.yaw,pitch,r));
 return next;
}
function pivotStep(s,end,heel,toe){
 if(s.pitch*end<0){
  const mid=rotateSegment(s,0,pivotFor(s.pitch,heel,toe));
  return rotateSegment(mid,end,pivotFor(end,heel,toe));
 }
 return rotateSegment(s,end,pivotFor(s.pitch===0?end:s.pitch,heel,toe));
}
// Reference origin computed directly in a fixed sagittal world coordinate
// basis: translation of the origin relative to the previous pivot, and
// if crossing zero, the sum of two fixed-anchor displacements.
// It does not call the candidate rotateSegment/pivotStep/point.
function oracle(f,pitch){
 const s=f.landing,a=s.pitch,b=pitch,h=f.heel,t=f.toe;
 const oA=a>=0?-h:t,oB=b>=0?-h:t,c=Math.cos(s.yaw),si=Math.sin(s.yaw);
 let x,z;
 if(a*b<0){
  x=oA*(Math.cos(a)-1)+oB*(1-Math.cos(b));
  z=oA*Math.sin(a)-oB*Math.sin(b);
 }else{
  const k=a===0?oB:oA;
  x=k*(Math.cos(a)-Math.cos(b));z=k*(Math.sin(a)-Math.sin(b));
 }
 // Independent absolute rigid material point positions in world frame.
 const pos=[s.p[0]+c*x,s.p[1]+si*x,s.p[2]+z];
 const samples=f.points.map(([px,py,pz])=>{
  const forward=px*Math.cos(b)-pz*Math.sin(b);
  return [pos[0]+c*forward-si*py,pos[1]+si*forward+c*py,pos[2]+px*Math.sin(b)+pz*Math.cos(b)];
 });
 return {pitch,p:pos,samples};
}
function validHistory(f){
 const a=f.previous,b=f.landing;
 return a&&b&&a.tick+1===b.tick&&a.leg===b.leg&&a.owner===b.owner&&a.airborne===true&&b.airborne===false&&
 [a.pitch,b.pitch,a.yaw,b.yaw].every(Number.isFinite)&&Math.abs(a.pitch)<.6&&Math.abs(b.pitch)<.6&&a.yaw===b.yaw&&
 [a.p,b.p].every(v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite));
}
function selectRate(f,mode){
 if(!validHistory(f))return {kind:'unknown-history'};
 const landingRate=wrap(f.landing.pitch-f.previous.pitch)/dt;
 const rate=mode===0?f.oldSupportRate:mode===1?0:landingRate;
 if(!Number.isFinite(landingRate)||Math.abs(landingRate)>100||!Number.isFinite(rate)||Math.abs(rate)>100)return {kind:'unknown-history'};
 return {kind:'rate',rate,landingRate};
}
function pitchFromRate(f,rate){
 const r=clamp(f.targetRate,rate-f.angularSlew*dt,rate+f.angularSlew*dt);
 return {rate:r,pitch:f.landing.pitch+r*dt};
}
function accel(points0,points1,points2){
 return points2.map((p,i)=>mul(add(sub(p,mul(points1[i],2)),points0[i]),1/(dt*dt)));
}
function verdict(a){return Math.abs(a-CAP)<=EPS?'unknown-boundary':a>CAP?'reject':'pass';}
function makeFixture(f,view){
 const r=random((f.seed+Math.imul(view+1,51203))>>>0),yaw=(r()-.5)*2*Math.PI,sign=(f.index+view)%2?1:-1;
 const heel=.04+.04*r(),toe=.11+.045*r(),theta=(view===1||view===2)?sign*.001*(1+2*r()):view===3?0:sign*(.04+.12*r());
 const actualRate=view===4?0:sign*(1.2+7*r())*(view===1||view===2?-1:1);
 const angularSlew=140+350*r(),targetRate=(r()-.5)*8;
 const oldRate=view===4?actualRate:sign*(.5+8*r())*(view===5?-1:1);
 const oldSupportRate=(f.index%3===0&&view!==4)?-oldRate:oldRate;
 const y=(f.index+view)%2?'L':'R',owner='landing-'+f.id+'-'+view,tick=701+f.index;
 const points=[[.03+.04*r(),.014*(r()-.5),.045+.04*r()],[-heel,0,0],[toe,0,0],[-.035,0,.06]];
 const land={p:[3*(r()-.5),3*(r()-.5),-pivotFor(theta,heel,toe)*Math.sin(theta)],yaw,pitch:theta,tick,leg:y,airborne:false,owner};
 const pre=pivotStep(land,theta-actualRate*dt,heel,toe);
 const offset=localWorld(yaw,0,[(r()-.5)*.0014,(r()-.5)*.0007,.00003+.00025*r()]);
 const previous={...pre,p:add(pre.p,offset),tick:tick-1,airborne:true};
 const result={heel,toe,points,landing:land,previous,oldSupportRate,targetRate,angularSlew};
 if(view===2||view===5){
  // Boundary-control recipe: adjust only the previous airborne horizontal
  // translation (not the pivot geometry, rate or following guard) so the
  // independent reference acceleration is near a declared threshold.
  // No candidate outcome is used to construct this observation.
  const q=oracle(result,pitchFromRate(result,actualRate).pitch),axis=[Math.cos(yaw),Math.sin(yaw),0];
  const aa=accel(points.map(v=>point(previous,v)),points.map(v=>point(land,v)),q.samples)[0];
  const parallel=dot(aa,axis),perp=norm(sub(aa,mul(axis,parallel)));
  const target=CAP+(f.index%4===0?0:f.index%4===1?-.2:f.index%4===2?.2:3);
  if(perp<target){
   const desired=(f.index%2?1:-1)*Math.sqrt(target*target-perp*perp);
   result.previous={...previous,p:add(previous.p,mul(axis,dt*dt*(desired-parallel)))};
  }
 }
 return result;
}
function compare(f,mode){
 const selected=selectRate(f,mode);if(selected.kind!=='rate')return {ok:true,unknown:true,loss:0};
 const actualRate=selected.landingRate,expectedPitch=pitchFromRate(f,actualRate).pitch,expected=oracle(f,expectedPitch);
 const nextPitch=pitchFromRate(f,selected.rate).pitch,trial=pivotStep(f.landing,nextPitch,f.heel,f.toe);
 const last=f.points.map(v=>point(f.previous,v)),landing=f.points.map(v=>point(f.landing,v)),next=f.points.map(v=>point(trial,v));
 const refA=accel(last,landing,expected.samples),gotA=accel(last,landing,next),ref=norm(refA[0]),got=norm(gotA[0]);
 const reference=verdict(ref),predicted=verdict(got);
 const falsePass=Number(predicted==='pass'&&reference==='reject'),falseReject=Number(predicted==='reject'&&reference==='pass');
 const boundaryMismatch=Number((reference==='unknown-boundary'||predicted==='unknown-boundary')&&reference!==predicted);
 // Independent floor and rigidity checks on all samples along the
 // actual piecewise pivot sweep (mathematical ground-contact model).
 let floor=Infinity,rigidity=0,pivotResidual=0,anchorDrift=0;
 const a=f.landing.pitch,b=nextPitch,trace=[f.landing,trial,f.previous];
 for(let j=1;j<16;j++)trace.push(pivotStep(f.landing,a+(b-a)*j/16,f.heel,f.toe));
 const oldPivot=pivotFor(a===0?b:a,f.heel,f.toe),newPivot=pivotFor(b,f.heel,f.toe),anchor=point(f.landing,[oldPivot,0,0]);
 const switchedAnchor=oracle(f,0).samples[newPivot===-f.heel?1:2];
 for(const s of trace){
  const h=point(s,[-f.heel,0,0]),t=point(s,[f.toe,0,0]);
  floor=Math.min(floor,h[2],t[2]);
  rigidity=Math.max(rigidity,Math.abs(norm(sub(h,t))-f.heel-f.toe));
  if(s!==f.previous){
   pivotResidual=Math.max(pivotResidual,Math.abs(Math.min(h[2],t[2])));
   const switched=a*b<0&&s.pitch*a<0;
   const x=point(s,[switched?newPivot:oldPivot,0,0]);
   anchorDrift=Math.max(anchorDrift,norm(sub(x,switched?switchedAnchor:anchor)));
  }
 }
 const positionError=Math.max(...next.map((p,i)=>norm(sub(p,expected.samples[i]))));
 const accelError=Math.max(...gotA.map((v,i)=>norm(sub(v,refA[i]))));
 const angleError=Math.abs(nextPitch-expectedPitch);
 const loss=1000*(falsePass+falseReject+boundaryMismatch)+accelError/CAP+angleError+positionError;
 // The hard guards certify this artificial rigidity/floor math only.
 // Both actual feasibility classes are allowed in the diagnostic.
 return {ok:[loss,floor,rigidity,pivotResidual,anchorDrift].every(Number.isFinite)&&floor>=-1e-10&&rigidity<1e-10&&pivotResidual<1e-10&&anchorDrift<1e-10,
   loss,unknown:false,refAccel:ref,trialAccel:got,selectedRate:selected.rate,actualRate,reference,predicted,falsePass,falseReject,boundaryMismatch,
   positionError,accelError,angleError,floor,rigidity,pivotResidual,anchorDrift,crossing:a*b<0};
}
function evaluate({mode},fixture){
 if(![0,1,2].includes(mode)||!Number.isSafeInteger(fixture.seed)||!Number.isInteger(fixture.index)||fixture.index<0||typeof fixture.id!=='string')return {ok:false,loss:1e9};
 const measurements=Array.from({length:6},(_,view)=>compare(makeFixture(fixture,view),mode));
 const max=k=>Math.max(...measurements.map(q=>q[k])),sum=k=>measurements.reduce((a,q)=>a+q[k],0);
 return {ok:measurements.every(q=>q.ok&&!q.unknown),loss:sum('loss')/measurements.length,views:6,falsePass:sum('falsePass'),falseReject:sum('falseReject'),boundaryMismatch:sum('boundaryMismatch'),
  maxAccelError:max('accelError'),maxPointError:max('positionError'),maxAngleError:max('angleError'),maxRigidity:max('rigidity'),maxPivotResidual:max('pivotResidual'),maxAnchorDrift:max('anchorDrift'),crossings:measurements.filter(q=>q.crossing).length,measurements};
}
module.exports={evaluate,makeFixture,compare,point,pivotStep,oracle,selectRate,pitchFromRate};
