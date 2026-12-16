'use strict';
// Generated contact and ballistic-free swing samples, 480 Hz. This
// fixture tests velocity estimation only; it is not a human motion model.
function evaluate(profile,f) {
 const {blend,window}=profile, dt=1/480;
 const N=f.n, T=N*dt;
 if(!(blend>=0&&blend<=1&&window>0&&window<=1)) return {ok:false,loss:1e9};
 const p0=[0,0,.035], v=f.v, a=f.a, jerk=f.j;
 const contact=k=>p0.map((x,i)=>x+v[i]*k*dt+.5*a[i]*(k*dt)**2+jerk[i]*(k*dt)**3/6);
 const sub=(x,y)=>x.map((u,i)=>u-y[i]);
 const scale=(x,s)=>x.map(u=>u*s);
 const add=(x,y)=>x.map((u,i)=>u+y[i]);
 const D=(x,y)=>scale(sub(x,y),1/dt);
 const bwd=D(contact(0),contact(-1));
 const bias=scale(sub(bwd,D(contact(-1),contact(-2))),.5);
 const end=f.end;
 const smooth=t=>t*t*t*(10+t*(-15+6*t));
 function pose(k,b,w) {
  if(k<=0)return contact(k);
  if(k>=N)return end;
  const t=k/N,u=Math.min(1,t/w);
  const pos=add(add(p0,scale(sub(end,p0),smooth(t))),scale(bwd,T*t*(1-t)**3));
  return add(pos,scale(bias,b*k*dt*(1-u)**3));
 }
 function measure(b,w) {
  const samples=Array.from({length:N+5},(_,i)=>pose(i-2,b,w));
  const vs=samples.slice(1).map((p,i)=>D(p,samples[i]));
  const as=vs.slice(1).map((p,i)=>D(p,vs[i]));
  const js=as.slice(1).map((p,i)=>D(p,as[i]));
  const mags=x=>x.map(v=>Math.hypot(...v));
  const energy=x=>mags(x).reduce((s,v)=>s+v*v,0);
  const floor=Math.min(...samples.map(x=>x[2]));
  const maxSpeed=Math.max(...mags(vs)),maxAcceleration=Math.max(...mags(as));
  const launchError=Math.hypot(...sub(add(bwd,scale(bias,b)),v));
  return {launchError,floor,maxSpeed,maxAcceleration,accelerationEnergy:energy(as),jerkEnergy:energy(js)};
 }
 const base=measure(0,1),m=measure(blend,window);
 const unchanged=JSON.stringify(pose(0,blend,window))===JSON.stringify(contact(0))&&JSON.stringify(pose(N,blend,window))===JSON.stringify(end);
 const keys=['maxSpeed','maxAcceleration','accelerationEnergy','jerkEnergy'];
 const ok=unchanged&&m.floor>=0&&keys.every(k=>m[k]<=base[k]+1e-8);
 return {ok,loss:m.launchError,...m};
}
module.exports={evaluate};
