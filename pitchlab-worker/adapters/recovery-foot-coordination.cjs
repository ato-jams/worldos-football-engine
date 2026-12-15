'use strict';
// Synthetic planar rigid foot recovery. The arbitrary fixtures are not
// fitted to a person, a recording, or private implementation.
const hz=480;
const sub=(a,b)=>a.map((v,i)=>v-b[i]),norm=v=>Math.hypot(...v);
const ease=t=>6*t**5-15*t**4+10*t**3;
function make(f,profile){
 const {samples,dx,dy,angle,heel,toe,bend,late}=f;
 const rows=[];
 for(let j=0;j<=samples;j++){
  const t=j/samples,u=ease(t),h=256*t**4*(1-t)**4;
  const yaw=angle*(1-u+profile.timing*h*(2*t-1));
  const reference=[dx*u,dy*u+bend*h*(t-late)];
  // A translation relative to the nominal orientation can retain the
  // path of a point nearer the heel while turning the free foot.
  const nominal=angle*(1-u);
  const along=[Math.cos(yaw),Math.sin(yaw)];
  const shift=sub(along,[Math.cos(nominal),Math.sin(nominal)]);
  const p=reference.map((v,i)=>v+profile.pivot*shift[i]);
  rows.push({p,yaw,pts:[p,p.map((v,i)=>v-heel*along[i]),p.map((v,i)=>v+toe*along[i])]});
 }
 return rows;
}
function stats(rows,f){
 const points=Array.from({length:3},()=>({speed:0,peak:0,energy:0,jerk:0}));
 let rigid=0,angular=0;
 for(let i=0;i<rows.length;i++){
  const r=rows[i];
  rigid=Math.max(rigid,Math.abs(norm(sub(r.pts[2],r.pts[1]))-f.heel-f.toe));
  if(i)angular=Math.max(angular,Math.abs(r.yaw-rows[i-1].yaw)*hz);
 }
 for(let k=0;k<points.length;k++){
  let v=[0,0],a=[0,0];const stat=points[k];
  for(let j=1;j<=rows.length+1;j++){
   const nv=j<rows.length?sub(rows[j].pts[k],rows[j-1].pts[k]).map(x=>x*hz):[0,0];
   const na=sub(nv,v).map(x=>x*hz);
   stat.speed=Math.max(stat.speed,norm(nv));stat.peak=Math.max(stat.peak,norm(na));
   stat.energy+=norm(na)**2;stat.jerk+=norm(sub(na,a))**2;
   v=nv;a=na;
  }
 }
 return {points,rigid,angular};
}
function evaluate(profile,f){
 const raw=make(f,{timing:0,pivot:0}),trial=make(f,profile),before=stats(raw,f),after=stats(trial,f);
 const fixed=[0,raw.length-1].every(k=>raw[k].pts.every((p,j)=>norm(sub(p,trial[k].pts[j]))<1e-10));
 const monotonic=trial.every((r,k)=>!k||(r.yaw-trial[k-1].yaw)*f.angle<=1e-10);
 const guard=after.points.every((p,i)=>Object.keys(p).every(key=>p[key]<=before.points[i][key]+1e-8));
 return {ok:fixed&&monotonic&&guard&&after.rigid<1e-10,loss:after.points[2].peak, ...after,fixed,monotonic,guard};
}
module.exports={evaluate};
