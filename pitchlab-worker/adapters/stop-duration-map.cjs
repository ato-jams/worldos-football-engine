'use strict';
// Public artificial scalar stop-family, finite duration map.
// Every fast rejection still contains an exact sampled reference witness.
// A failed/ambiguous prefilter never proves actual physical infeasibility.
const {abs,min,max,ceil,floor,sqrt}=Math;
const EPS=1e-9;
function domain(f,n) {
 if (!f || !Number.isSafeInteger(n) || n<3 || n>512 ||
   !['x','v','a','priorV','dt','plane','planeV','offset','accelCap','orientation'].every(k=>Number.isFinite(f[k])) ||
   f.dt<1/1024 || f.dt>1/32 || abs(f.x)>100 || abs(f.v)>10 || abs(f.a)>1000 ||
   abs(f.priorV)>20 || abs(f.plane)>120 || abs(f.planeV)>10 || abs(f.offset)>.25 || f.accelCap<0 ||
   abs(f.orientation)!==1 || !Number.isFinite(f.clockSkew) || abs(f.clockSkew)>=.4) return false;
 return true;
}
function time(f,n,k) {
 // Explicit alternate clock is an artificial test of unsupported premises.
 // Alternating durations are exact from this timestamp; time never resets.
 return (k+((k%2)?f.clockSkew:0))*f.dt;
}
function reference(f,n) {
 const T=time(f,n,n),v=f.v*T,a=f.a*T*T;
 // Construct from endpoint position, velocity 0, acceleration 0.
 const disp=(f.x+v/2+a/12+f.offset)-f.x;
 const c=[f.x,v,a/2,10*disp-6*v-1.5*a,-15*disp+8*v+1.5*a,6*disp-3*v-.5*a];
 return {T,c};
}
function poly(c,u) {let p=0;for(let i=c.length-1;i>=0;i--)p=p*u+c[i];return p;}
function reduced(f,n) {
 const T=n*f.dt,v=f.v*T,a=f.a*T*T;
 return [f.x,v,a/2,-v-2*a/3,v/2+a/4];
}
function work(){return {positionEvals:0,guardChecks:0,approxEvals:0,rootSteps:0,fastReject:0,fullFallback:0,unsupported:0,unknown:0,nearBoundary:0};}
function evaluator(f,n,stats) {
 const {T,c}=reference(f,n),cache=new Map;
 function pos(k) {
  if(!cache.has(k)){stats.positionEvals++;cache.set(k,poly(c,time(f,n,k)/T));}
  return cache.get(k);
 }
 function clearance(k) {
  stats.guardChecks++;
  return f.orientation*(f.plane+f.planeV*time(f,n,k)-pos(k));
 }
 function acceleration(k) {
  stats.guardChecks++;
  const d=time(f,n,k)-time(f,n,k-1);
  const v=(pos(k)-pos(k-1))/d;
  const prior=k===1?f.priorV:(pos(k-1)-pos(k-2))/(time(f,n,k-1)-time(f,n,k-2));
  return (v-prior)/d;
 }
 // This is the exact reference guard, not an approximate poly derivative.
 function violation(k,kind) {
  const residual=kind==='clearance'?-clearance(k):abs(acceleration(k))-f.accelCap;
  return {k,kind,residual};
 }
 return {violation};
}
function full(n,e,stats) {
 stats.fullFallback++;
 for(let k=0;k<=n;k++){
  const a=e.violation(k,'clearance');if(a.residual>EPS)return {label:'reject',...a};
  if(k){const b=e.violation(k,'acceleration');if(b.residual>EPS)return {label:'reject',...b};}
 }
 return {label:'pass'};
}
function criticalTicks(f,n,stats) {
 const c=reduced(f,n),T=n*f.dt,h=1/n;
 // Signed projected clearance q(u) = orientation*(plane(t) - x(t)).
 const q=c.map(x=>-f.orientation*x);
 q[0]+=f.orientation*f.plane;q[1]+=f.orientation*f.planeV*T;
 const qd=[q[1],2*q[2],3*q[3],4*q[4]];
 const approx=(p,u)=>{stats.approxEvals++;return poly(p,u);};
 // Critical points of q' partition [0,1] into monotone parts. This is
 // only a witness ordering; ambiguous roots/roundoff cannot reject alone.
 const aa=3*qd[3],bb=2*qd[2],cc=qd[1],cuts=[0,1];
 if(abs(aa)<1e-14) {
  if(abs(bb)>1e-14){const u=-cc/bb;if(u>0&&u<1)cuts.push(u);}
 } else {
  const d=bb*bb-4*aa*cc;
  if(d>=0){
   const r=sqrt(d),stable=-.5*(bb+(bb>=0?r:-r));
   for(const u of stable===0?[-bb/(2*aa)]:[stable/aa,cc/stable])if(u>0&&u<1)cuts.push(u);
  }
 }
 cuts.sort((a,b)=>a-b);
 const qs=new Set([0,n]);
 function around(set,u,lo=0){
  const k=floor(u*n);
  for(let j=k-1;j<=k+2;j++)if(j>=lo&&j<=n)set.add(j);
 }
 // Also sample turning cuts, useful for repeated / almost repeated roots.
 for(const u of cuts)around(qs,u);
 for(let i=1;i<cuts.length;i++) {
  let lo=cuts[i-1],hi=cuts[i],a=approx(qd,lo),b=approx(qd,hi);
  if(a===0||b===0||Math.sign(a)===Math.sign(b))continue;
  for(let j=0;j<40&&(hi-lo)*n>.125;j++){
   stats.rootSteps++;
   const m=(lo+hi)/2,am=approx(qd,m);
   if(am===0){lo=hi=m;break;}
   if(Math.sign(am)===Math.sign(a)){lo=m;a=am;}else{hi=m;}
  }
  around(qs,(lo+hi)/2);
 }
 // For k>=2, discrete acceleration is a quadratic in u = k/n:
 // [p(u)-2p(u-h)+p(u-2h)] / dt^2.
 const d0=(2*h*h*c[2]-6*h*h*h*c[3]+14*h**4*c[4])/f.dt**2;
 const d1=(6*h*h*c[3]-24*h**3*c[4])/f.dt**2;
 const d2=12*h*h*c[4]/f.dt**2;
 const as=new Set([2,n]);
 if(abs(d2)>1e-14){const u=-d1/(2*d2);if(u>=2/n&&u<=1)around(as,u,2);}
 let best={kind:'acceleration',k:1,r:abs(((approx(c,h)-approx(c,0))/f.dt-f.priorV)/f.dt)/max(.5,f.accelCap)-1};
 const tryBest=(kind,k,r)=>{if(r>best.r)best={kind,k,r};};
 // Normalize for ranking only; real guard unchanged.
 for(const k of qs)tryBest('clearance',k,-approx(q,k/n)/max(.001,abs(q[0])));
 for(const k of as)tryBest('acceleration',k,abs(approx([d0,d1,d2],k/n))/max(.5,f.accelCap)-1);
 return best;
}
function classify(f,n,mode,stats=work()){
 if(!domain(f,n)){stats.unknown++;return {label:'unknown'};}
 const e=evaluator(f,n,stats);
 if(mode!==0&&(f.clockSkew!==0||f.offset!==0)){
  stats.unsupported++;return full(n,e,stats);
 }
 let witness;
 if(mode===1){
  // Last position is free to compute first; its strict violation rejects.
  witness={kind:'clearance',k:n};
 }else if(mode===2){
  const b=criticalTicks(f,n,stats);
  // No plausible strict violation -> no speculative sample.
  if(b.r>1e-8)witness=b;
 }
 if(witness){
  const w=e.violation(witness.k,witness.kind);
  if(w.residual>EPS*8){stats.fastReject++;return {label:'reject',...w};}
  if(abs(w.residual)<=EPS*8)stats.nearBoundary++;
 }
 return full(n,e,stats);
}
function map(f,durations,mode,stats=work()){
 const rows=durations.map(n=>({n,...classify(f,n,mode,stats)}));
 const admissible=rows.filter(x=>x.label==='pass').map(x=>x.n);
 const unresolved=rows.filter(x=>x.label==='unknown').map(x=>x.n);
 return {rows,admissible,unresolved,shortest:admissible.length?min(...admissible):null};
}
const rng=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
function fixture(rec,j){
 const r=rng((rec.seed+Math.imul(j+1,124587))>>>0);
 const sign=(j%2===0?1:-1),x=(r()-.5)*(rec.family?160:2),dt=1/(rec.family?192+128*r():240);
 const v=sign*(.18+2.8*r()),a=sign*(r()-.35)*110;
 const priorV=v+(r()-.5)*dt*100;
 const gap=.005+.24*r(),closing= j%5!==0;
 const orientation=sign,plane=x+orientation*gap,planeV=closing?sign*(-.10+.8*r()):sign*(2.5+2*r());
 const f={x,v,a,priorV,dt,plane,planeV,offset:0,accelCap:30+140*r(),orientation,clockSkew:0};
 if(j%6===0){f.v=-v;f.a=-a;} // opposite direction
 if(j%7===0){f.v=0;f.a=0;f.priorV=0;} // stationary initial
 if(j%9===0){f.planeV=0;}
 if(j%11===0){f.offset=sign*.005;} // nonzero endpoint bias
 if(j%13===0){f.clockSkew=.125;} // asymmetric sampled clock
 if(j%17===0)f.accelCap=-1; // unknown input
 const durations=Array.from({length:20},(_,k)=>(3+k*(rec.family?4:3)));
 if(j===1){
  // Construct one near-boundary endpoint from independent general PVA.
  const n=durations[7],ref=reference(f,n);
  f.plane=poly(ref.c,1)-f.planeV*ref.T+orientation*EPS/2;
 }
 if(j===2){
  // Put the acceleration cap within numerical boundary slack at one sample.
  const n=durations[5],ref=reference(f,n),p=k=>poly(ref.c,time(f,n,k)/ref.T);
  f.accelCap=abs(((p(1)-p(0))/time(f,n,1)-f.priorV)/time(f,n,1))+EPS/2;
 }
 return {f,durations};
}
function evaluate({mode},rec){
 if(![0,1,2].includes(mode)||!Number.isSafeInteger(rec.seed)||![0,1].includes(rec.family))return {ok:false,loss:1e9};
 const rows=[];
 for(let j=0;j<16;j++){
  const {f,durations}=fixture(rec,j),base=work(),trial=work();
  const a=map(f,durations,0,base),b=map(f,durations,mode,trial);
  let falseReject=0,falsePass=0,unknownMismatch=0,invalidWitness=0;
  for(let k=0;k<a.rows.length;k++){
   const x=a.rows[k],y=b.rows[k];
   if(x.label!==y.label){if(y.label==='reject')falseReject++;if(y.label==='pass')falsePass++;if(y.label==='unknown'||x.label==='unknown')unknownMismatch++;}
   if(y.label==='reject'&&!(y.residual>EPS))invalidWitness++;
  }
  rows.push({base,trial,admissible:a.admissible,trialAdmissible:b.admissible,unresolved:a.unresolved,trialUnresolved:b.unresolved,shortest:a.shortest,trialShortest:b.shortest,falseReject,falsePass,unknownMismatch,invalidWitness});
 }
 const sum=k=>rows.reduce((s,x)=>s+x[k],0);
 const exactSamples=rows.reduce((s,x)=>s+x.base.positionEvals,0),trialSamples=rows.reduce((s,x)=>s+x.trial.positionEvals,0);
 return {ok:!sum('falseReject')&&!sum('falsePass')&&!sum('unknownMismatch')&&!sum('invalidWitness')&&rows.every(x=>x.shortest===x.trialShortest),loss:trialSamples/max(1,exactSamples),exactSamples,trialSamples,falseReject:sum('falseReject'),falsePass:sum('falsePass'),unknownMismatch:sum('unknownMismatch'),invalidWitness:sum('invalidWitness'),durationPairs:16*20,rows};
}
module.exports={time,reference,reduced,poly,work,classify,map,fixture,evaluate,criticalTicks};
