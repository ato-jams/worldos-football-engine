'use strict';
// Synthetic lift-off path: no private code/data, no empirical claim.
// Regularized least squares on discrete acceleration in the movable
// interval, with a compact yaw perturbation and fixed early/late joins.
const norm=v=>Math.hypot(...v),sub=(a,b)=>a.map((x,i)=>x-b[i]),add=(a,b)=>a.map((x,i)=>x+b[i]);
const s=t=>t**3*(10-15*t+6*t*t);
function sample(f,profile){
 return Array.from({length:f.n+1},(_,k)=>{
  const t=k/f.n,u=s(t),b=64*t**3*(1-t)**3;
  const uYaw=Math.max(0,Math.min(1,(k-2)/(Math.floor(f.n*profile.end)-2)));
  const yaw=f.yaw*s(t)+profile.yawShift*64*uYaw**3*(1-uYaw)**3;
  const p=[f.dx*u,f.dy*u+f.amp*b*Math.exp(-(((t-.19)/.11)**2)),f.lift*b];
  const ax=[Math.cos(yaw),Math.sin(yaw),0];
  return {p,heel:p.map((x,i)=>x-f.heel*ax[i]),toe:p.map((x,i)=>x+f.toe*ax[i])};
 });
}
function measure(path,f){
 const metrics={};let floor=Infinity,rigid=0,clear=Infinity;
 for(const r of path){
  floor=Math.min(floor,r.p[2]);rigid=Math.max(rigid,Math.abs(norm(sub(r.heel,r.toe))-f.heel-f.toe));
  for(const obs of f.obstacles){
   const v=sub(r.toe,r.heel),a=sub(obs.slice(0,3),r.heel),t=Math.max(0,Math.min(1,a.reduce((sum,x,i)=>sum+x*v[i],0)/norm(v)**2));
   clear=Math.min(clear,norm(a.map((x,i)=>x-t*v[i]))-obs[3]);
  }
 }
 for(const key of ['p','heel','toe']){
  const v=path.slice(1).map((r,k)=>sub(r[key],path[k][key]).map(x=>x*480)),a=v.slice(1).map((r,k)=>sub(r,v[k]).map(x=>x*480));
  metrics[key]={speed:Math.max(...v.map(norm)),peak:Math.max(...a.map(norm)),energy:a.reduce((sum,r)=>sum+norm(r)**2,0),jerk:a.slice(1).reduce((sum,r,k)=>sum+norm(sub(r,a[k]))**2,0)};
 }
 return {metrics,floor,rigid,clear};
}
function evaluate(profile,f){
 const baseline=sample(f,{...profile,yawShift:0});
 const raw=sample(f,profile),base=measure(baseline,f),start=2,end=Math.floor(f.n*profile.end),n=end-start-1;
 const A=Array.from({length:n},(_,i)=>Array.from({length:n},(_,j)=>i===j?profile.lambda:0));
 const b=Array.from({length:n},()=>[0,0,0]);
 for(let k=0;k<raw.length-2;k++){
  const point=r=>r.p.map((x,i)=>(1-profile.toeWeight)*x+profile.toeWeight*r.toe[i]);
  const v=point(raw[k]).map((x,i)=>x-2*point(raw[k+1])[i]+point(raw[k+2])[i]);
  const c=[1,-2,1];
  for(let r=0;r<3;r++){const i=k+r-start-1;if(i<0||i>=n)continue;b[i]=b[i].map((x,axis)=>x-c[r]*v[axis]);for(let t=0;t<3;t++){const j=k+t-start-1;if(j>=0&&j<n)A[i][j]+=c[r]*c[t];}}
 }
 // Dense elimination is intentional for this small independent test.
 for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
  const w=A[j][i]/A[i][i];for(let k=i;k<n;k++)A[j][k]-=w*A[i][k];b[j]=b[j].map((x,axis)=>x-w*b[i][axis]);
 }
 const delta=Array.from({length:n},()=>[0,0,0]);
 for(let i=n-1;i>=0;i--)for(let axis=0;axis<3;axis++){let v=b[i][axis];for(let j=i+1;j<n;j++)v-=A[i][j]*delta[j][axis];delta[i][axis]=v/A[i][i];}
 const shifts=raw.map((_,k)=>k<=start||k>=end?[0,0,0]:delta[k-start-1].map((x,i)=>i===2?0:profile.blend*x));
 const trial=raw.map((r,k)=>Object.fromEntries(Object.entries(r).map(([key,x])=>[key,add(x,shifts[k])])));
 const result=measure(trial,f),maxShift=Math.max(...shifts.map(norm)),fixed=trial.every((r,k)=>(k>start&&k<end)||['p','heel','toe'].every(key=>norm(sub(r[key],baseline[k][key]))===0));
 const guard=['p','heel','toe'].every(key=>Object.keys(result.metrics[key]).every(m=>result.metrics[key][m]<=base.metrics[key][m]+1e-7));
 return {ok:guard&&fixed&&Math.abs(profile.yawShift)<=.06&&maxShift<=.018&&result.floor>=-1e-10&&result.rigid<1e-10&&result.clear>=0,loss:result.metrics.toe.peak,...result,maxShift,fixed,guard};
}
module.exports={evaluate};
