'use strict';
// Independent artificial rigid shoe model (not extracted from Sites).
const hz=480, norm=x=>Math.hypot(...x), sub=(a,b)=>a.map((v,i)=>v-b[i]), add=(a,b,s=1)=>a.map((v,i)=>v+s*b[i]);
const ease=t=>t*t*t*(10+t*(-15+6*t));
const bump=t=>t<0||t>1?0:64*t**3*(1-t)**3;
function make(f){
 const rows=[];
 for(let k=0;k<=f.samples;k++){
  const t=k/f.samples,u=ease(t),yaw=f.angle*(1-u);
  const p=[f.dx*u,f.dy*u+f.bend*bump(t)*(t-f.skew),f.lift*bump(t)];
  const axis=[Math.cos(yaw),Math.sin(yaw),0];
  rows.push({p,yaw,heel:add(p,axis,-f.heel),toe:add(p,axis,f.toe)});
 }
 return rows;
}
function stats(rows,f){
 const points={}; let floor=Infinity,rigid=0,clearance=Infinity;
 for(const r of rows){
  floor=Math.min(floor,r.heel[2],r.toe[2]);
  const segment=sub(r.toe,r.heel);
  rigid=Math.max(rigid,Math.abs(norm(segment)-f.heel-f.toe));
  for(const obstacle of [f.ball,f.support]){
   const a=sub(obstacle.slice(0,3),r.heel);
   const u=Math.max(0,Math.min(1,a.reduce((s,v,i)=>s+v*segment[i],0)/norm(segment)**2));
   clearance=Math.min(clearance,norm(sub(a,segment.map(v=>v*u)))-obstacle[3]);
  }
 }
 for(const name of ['p','heel','toe']){
  let speed=0,peak=0,energy=0,jerk=0,at=0,vector=[0,0,0],v=[0,0,0],a=[0,0,0];
  for(let k=1;k<=rows.length;k++){
   const nv=k<rows.length?sub(rows[k][name],rows[k-1][name]).map(x=>x*hz):[0,0,0];
   const na=sub(nv,v).map(x=>x*hz);
   speed=Math.max(speed,norm(nv));if(norm(na)>peak){peak=norm(na);at=k-1;vector=na;}
   energy+=norm(na)**2;jerk+=norm(sub(na,a))**2;v=nv;a=na;
  }
  points[name]={speed,peak,energy,jerk,at,vector};
 }
 return {points,floor,rigid,clearance};
}
function evaluate(profile,f){
 const raw=make(f),before=stats(raw,f),a=before.points.toe.vector.slice();
 if(profile.horizontal)a[2]=0;
 const dir=norm(a)?a.map(x=>x/norm(a)):[0,0,0],centre=before.points.toe.at;
 const half=Math.round(f.samples*profile.window),lo=Math.max(2,centre-half),hi=Math.min(f.samples-2,centre+half);
 const trial=raw.map((r,k)=>{
  const w=hi>lo?profile.shift*bump((k-lo)/(hi-lo)):0;
  return {...r,p:add(r.p,dir,w),heel:add(r.heel,dir,w),toe:add(r.toe,dir,w)};
 });
 const after=stats(trial,f);
 const fixed=[0,1,f.samples-1,f.samples].every(k=>['p','heel','toe'].every(n=>norm(sub(raw[k][n],trial[k][n]))<1e-12));
 const jointGuard=['p','heel','toe'].every(n=>['speed','peak','energy','jerk'].every(m=>after.points[n][m]<=before.points[n][m]+1e-8));
 const valid=after.floor>=-1e-10&&after.clearance>=0&&after.rigid<1e-10&&fixed&&jointGuard;
 return {ok:valid,loss:after.points.toe.peak,...after,fixed,jointGuard};
}
module.exports={evaluate};
