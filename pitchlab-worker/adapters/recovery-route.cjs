'use strict';
// Independent synthetic recovery path with a swept planar obstacle.
// Same discrete bending-energy principle, not a full shoe/body simulation.
const norm=p=>Math.hypot(...p), sub=(a,b)=>a.map((v,i)=>v-b[i]);
const add=(a,b)=>a.map((v,i)=>v+b[i]),mul=(a,x)=>a.map(v=>v*x);
function evaluate(profile,f){
 const dt=1/480,N=f.samples,passes=profile.passes;
 if(!Number.isInteger(passes)||passes<0||passes>64||N<18)throw Error('invalid bounded trial');
 const P=Array.from({length:N+1},(_,i)=>{
  const t=i/N,e=Math.sin(Math.PI*t)**2;
  return [f.distance*t*t*(3-2*t),e*(f.height+f.ripple*Math.sin(f.cycles*Math.PI*2*t))];
 });
 const centre=[f.distance*.5,f.obstacleY],rad=f.radius,clear=p=>p[1]>=0&&norm(sub(p,centre))>=rad;
 if(!P.every(clear))throw Error('invalid fixture');
 const start=P.map(p=>p.slice());
 const a=i=>norm(sub(add(P[i-1],P[i+1]),mul(P[i],2))),v=i=>norm(sub(P[i],P[i-1]));
 const A=()=>Math.max(...P.slice(1,-1).map((_,i)=>a(i+1)));
 const V=()=>Math.max(...P.slice(1).map((_,i)=>v(i+1)));
 const capA=A(),capV=V();
 let updates=0;
 for(let pass=0;pass<passes;pass++)for(let k=6;k<=N-6;k++){
  const i=pass%2?N-k:k,old=P[i];
  const goal=mul(sub(mul(add(P[i-1],P[i+1]),4),add(P[i-2],P[i+2])),1/6);
  const cost=()=>a(i-1)**2+a(i)**2+a(i+1)**2,initial=cost();
  for(const r of [.8,.4,.2]){
   const p=add(old,mul(sub(goal,old),r));if(!clear(p))continue;
   P[i]=p;
   if(Math.max(a(i-1),a(i),a(i+1))<=capA+1e-10&&Math.max(v(i),v(i+1))<=capV+1e-10&&cost()<initial){updates++;break}
   P[i]=old;
  }
 }
 const accelerationRms=Math.sqrt(P.slice(1,-1).reduce((s,_,i)=>s+a(i+1)**2,0)/(N-1))/dt**2;
 const minClearance=Math.min(...P.map(p=>norm(sub(p,centre))-rad));
 const fixed=P.every((p,i)=>i>=6&&i<=N-6||norm(sub(p,start[i]))===0);
 const ok=fixed&&P.every(clear)&&A()<=capA+1e-9&&V()<=capV+1e-9;
 return {ok,loss:accelerationRms,peakAcceleration:A()/dt**2,peakSpeed:V()/dt,minClearance,updates,fixed};
}
module.exports={evaluate};
