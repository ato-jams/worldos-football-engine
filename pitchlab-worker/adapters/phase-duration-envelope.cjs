'use strict';
// Artificial fixed-clock phase timing only. No body or contact execution,
// private motion data, measured human caps, or game-runtime assets.
const EPS=1e-9, PAIR_SLACK=1e-7;
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]);
const mul=(a,k)=>a.map(x=>x*k),norm=a=>Math.hypot(...a),clamp=(x,l,h)=>Math.max(l,Math.min(h,x));
const finite3=x=>Array.isArray(x)&&x.length===3&&x.every(Number.isFinite)&&norm(x)<1000;
const validIntervals=(x)=>Array.isArray(x)&&x.length>=2&&x.length<=65&&x.every((p,i)=>p&&[p.u,p.lo,p.hi].every(Number.isFinite)&&p.u>=0&&p.u<=1&&p.lo>=0&&p.hi<=1&&p.lo<=p.hi&&(i===0||p.u>x[i-1].u))&&x[0].u===0&&x.at(-1).u===1;
function valid(f){return f&&validIntervals(f.intervals)&&[f.rate,f.dt,f.V,f.A].every(Number.isFinite)&&f.rate>=0&&f.rate<=20&&f.dt>=.001&&f.dt<=.02&&f.V>0&&f.V<50&&f.A>0&&f.A<10000&&[f.p0,f.p1,f.v0,f.v1,f.a0,f.a1,f.bubble].every(finite3)&&Array.isArray(f.ticks)&&f.ticks.length>0&&f.ticks.length<=128&&f.ticks.every((n,i)=>Number.isInteger(n)&&n>=4&&n<=4096&&(i===0||n>f.ticks[i-1]));}
function counts(){return {pvaSamples:0,loadSteps:0,loadBackSteps:0,pairTests:0,chordSamples:0,lowerTests:0,exactCalls:0};}
// Forward reachable interval under |da/dt| <= rate, then construct a
// backward witness. This is a distinct algorithm from all-pairs extrema.
// Small numerical slack is only for arithmetic round-off.
function loadReach(intervals,rate,T,work){
 if(!validIntervals(intervals)||!Number.isFinite(rate)||rate<0||!Number.isFinite(T)||T<=0)return {kind:'unknown',witness:null,violation:null};
 let path=[{lo:intervals[0].lo,hi:intervals[0].hi}];
 for(let j=1;j<intervals.length;j++){
  work.loadSteps++;const p=intervals[j],prev=path[j-1],h=(p.u-intervals[j-1].u)*T*rate;
  let lo=Math.max(p.lo,prev.lo-h),hi=Math.min(p.hi,prev.hi+h);
  if(lo>hi+EPS)return {kind:'reject',witness:null,violation:lo-hi};
  if(lo>hi)lo=hi=(lo+hi)/2;
  path.push({lo,hi});
 }
 let alpha=(path.at(-1).lo+path.at(-1).hi)/2,w=[alpha];
 for(let j=intervals.length-2;j>=0;j--){
  work.loadBackSteps++;alpha=clamp(alpha,path[j].lo,path[j].hi);w.push(alpha);
 }
 w.reverse();let violation=0;
 for(let j=0;j<w.length;j++){
  const p=intervals[j];violation=Math.max(violation,p.lo-w[j],w[j]-p.hi);
  if(j>0)violation=Math.max(violation,Math.abs(w[j]-w[j-1])-rate*T*(p.u-intervals[j-1].u));
 }
 return {kind:violation<=EPS*4?'pass':'unknown',witness:w,violation};
}
// Minimum required duration for the fixed, normalized share limits. For
// every pair i<j the gap between intervals cannot exceed rate*T*(u_j-u_i).
// The pair condition for ALL pairs is also sufficient for scalar Lipschitz
// feasibility, by forward interval propagation. We use it only to reject
// clearly impossible trial durations (not to skip the exact physical test).
function loadEnvelope(intervals,rate,work,mode=2){
 if(!validIntervals(intervals)||!Number.isFinite(rate)||rate<0)return null;
 let bound=0,maxPair=null,zeroRateImpossible=false;
 for(let i=0;i<intervals.length-1;i++)for(let j=i+1;j<intervals.length;j++){
  if(mode===1&&j!==i+1&&!(i===0&&j===intervals.length-1))continue;
  work.pairTests++;
  const p=intervals[i],q=intervals[j],gap=Math.max(0,q.lo-p.hi,p.lo-q.hi);
  if(rate===0){if(gap>PAIR_SLACK){zeroRateImpossible=true;maxPair={i,j,gap,du:q.u-p.u};}continue;}
  // Use a conservative gap slack before division (esp. nearly coincident
  // normalized stations). Never round duration upward when rejecting.
  const denom=rate*(q.u-p.u);
  if(!(denom>0))return null;
  const lower=Math.max(0,gap-PAIR_SLACK)/denom;
  if(!Number.isFinite(lower))return null;
  if(lower>bound){bound=lower;maxPair={i,j,gap,du:q.u-p.u};}
 }
 return {minimumDuration:zeroRateImpossible?null:bound,zeroRateImpossible,witness:maxPair};
}
// Endpoint quintic in Bernstein form + degree-six zero-P/V/A bubble.
// General endpoint velocities & accelerations are allowed; the controls
// therefore depend on T. Only a truly fixed normalized path may reuse
// chord-length bounds across candidate durations.
function controls(f,T){return [f.p0,add(f.p0,mul(f.v0,T/5)),add(add(f.p0,mul(f.v0,2*T/5)),mul(f.a0,T*T/20)),add(sub(f.p1,mul(f.v1,2*T/5)),mul(f.a1,T*T/20)),sub(f.p1,mul(f.v1,T/5)),f.p1];}
function point(b,bubble,u){
 const v=1-u,u2=u*u,v2=v*v,u3=u2*u,v3=v2*v;
 const w=[v3*v2,5*u*v3*v,10*u2*v3,10*u3*v2,5*u3*u*v,u3*u2],k=64*u3*v3;
 return [0,1,2].map(j=>w.reduce((q,z,i)=>q+z*b[i][j],k*bubble[j]));
}
// Independent finite-step oracle reconstructs velocities and acceleration
// from absolute point samples, not from derivative extrema or timing bounds.
function pvaOracle(f,n,work){
 const T=n*f.dt,b=controls(f,T);let p=f.p0,v=f.v0,peakV=0,peakA=0;
 for(let k=1;k<=n;k++){
  work.pvaSamples++;const q=point(b,f.bubble,k/n),w=mul(sub(q,p),1/f.dt),a=mul(sub(w,v),1/f.dt),speed=norm(w),acceleration=norm(a);
  if(![speed,acceleration].every(Number.isFinite))return {kind:'unknown',peakV,peakA};
  peakV=Math.max(peakV,speed);peakA=Math.max(peakA,acceleration);p=q;v=w;
  if(peakV>f.V+EPS||peakA>f.A+EPS)return {kind:'reject',peakV,peakA};
 }
 return {kind:'pass',peakV,peakA};
}
function loadAt(f,n){
 // If the normalized station constraints change with duration, the fixed
 // envelope is invalid. A distinct artificial case exercises this premise.
 if(f.fixedNormalizedIntervals)return f.intervals;
 const shift=.22*Math.sin(n*f.dt*3.7);
 return f.intervals.map((p,i)=>i===0||i===f.intervals.length-1?p:{u:p.u,lo:clamp(p.lo+shift,0,1),hi:clamp(p.hi+shift,0,1)});
}
function validClock(f){return f.fixedClock===true&&f.ticks.every(n=>f.intervals.every(p=>Math.abs(n*p.u-Math.round(n*p.u))<=1e-8));}
function exactTrial(f,n,work,loadFirst=false){
 work.exactCalls++;const T=n*f.dt;
 let a=null,p=null;
 if(loadFirst){a=loadReach(loadAt(f,n),f.rate,T,work);if(a.kind==='reject')return {kind:'reject',source:'load'};}
 p=pvaOracle(f,n,work);if(p.kind==='reject')return {kind:'reject',source:'pva'};
 if(!a)a=loadReach(loadAt(f,n),f.rate,T,work);
 if(a.kind==='reject')return {kind:'reject',source:'load'};
 return {kind:a.kind==='pass'&&p.kind==='pass'?'pass':'unknown',source:'exact',witness:a.witness,witnessViolation:a.violation,peakV:p.peakV,peakA:p.peakA};
}
// Discrete speed guard: when the path points at normalized stations are
// invariant with T and exactly on every candidate clock, accumulated
// chord lengths cannot exceed V*T. Otherwise use the endpoint distance
// only. This is not a continuous acceleration or material-point proof.
function distanceBound(f,work){
 if(!validClock(f)||f.sameMaterialPoint!==true||f.fixedEndpoints!==true)return 0;
 let distance=norm(sub(f.p1,f.p0));
 if([f.v0,f.v1,f.a0,f.a1].every(v=>norm(v)===0)){
  const b=controls(f,1);let previous=f.p0,total=0;
  for(const a of f.intervals.slice(1)){work.chordSamples++;const p=point(b,f.bubble,a.u);total+=norm(sub(p,previous));previous=p;}
  distance=Math.max(distance,total);
 }
 return Math.max(0,distance-PAIR_SLACK)/(f.V+EPS);
}
function search(f,mode){
 if(!valid(f)||![0,1,2,3,4,5].includes(mode))return {kind:'unknown',rows:[],work:counts(),first:null};
 const work=counts(),fixed=f.fixedNormalizedIntervals===true&&validClock(f),envelope=fixed&&mode>0&&mode!==4?loadEnvelope(f.intervals,f.rate,work,mode===1?1:2):null;
 const minPVA=(mode===3||mode===5)?distanceBound(f,work):0,rows=[];
 for(const n of f.ticks){
  const T=n*f.dt;work.lowerTests+=Number(Boolean(envelope))+Number(minPVA>0);
  if(envelope&&(envelope.zeroRateImpossible||T+EPS<envelope.minimumDuration)){rows.push({n,kind:'reject',source:'load-envelope'});continue;}
  if(minPVA>0&&T+EPS<minPVA){rows.push({n,kind:'reject',source:'path-distance'});continue;}
  rows.push({n,...exactTrial(f,n,work,mode===4||mode===5)});
 }
 return {kind:'compared',work,rows,first:rows.find(x=>x.kind==='pass')?.n??null,envelope,minPVADuration:minPVA};
}
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
// Exact one-axis interval for two fixed equal-width rectangular pressure
// patches, requested CoP along the line between their centers.
function copShareInterval(u,c,half,sep){const nominal=.5-c/sep,d=half/sep;return {u,lo:clamp(nominal-d,0,1),hi:clamp(nominal+d,0,1)};}
function makeFixture(f,view){
 const r=random((f.seed+Math.imul(view+1,75209))>>>0),hold=f.family===1,m=hold?[5,7,11][f.index%3]:[4,6,8][f.index%3],dt=1/(hold?[480,360,300][f.index%3]:[480,240,480][f.index%3]);
 const ticks=Array.from({length:18},(_,i)=>m*(5+i*(hold?7:8)));
 const phi=(r()-.5)*6.28,reflection=f.index%2?-1:1,tr=v=>[Math.cos(phi)*v[0]-Math.sin(phi)*v[1]*reflection,Math.sin(phi)*v[0]+Math.cos(phi)*v[1]*reflection,v[2]],p0=tr([2*r()-1,2*r()-1,.1]),p1=add(p0,tr([.15+.65*r(),.2*(r()-.5),.12*(r()-.5)])),zero=[0,0,0];
 let intervals=Array.from({length:m+1},(_,i)=>({u:i/m,lo:.05,hi:.95})),rate=.5+2*r(),V=1.25+1.25*r(),A=15+30*r(),v0=zero,v1=zero,a0=zero,a1=zero,bubble=tr([0,.12*(r()-.5),.04+.15*r()]);
 let fixedNormalizedIntervals=true,sameMaterialPoint=true,fixedEndpoints=true,fixedClock=true;
 const at=(i,lo,hi=lo)=>{intervals[i]={u:i/m,lo,hi};};
 if(view===0){at(0,.4);at(m,.6);}
 if(view===1){at(0,.85);at(m,.02);rate=.5+1.0*r();}
 if(view===2){at(0,.10);at(m-1,.90);at(m,.92);rate=.7+1.2*r();}
 if(view===3){at(0,.12);at(Math.floor(m/2),.78,.95);at(m,.18);rate=.8+1.5*r();v0=tr([.28,-.09,.02]);v1=tr([.18,.03,0]);a0=tr([1.2,0,.4]);a1=tr([0,-.6,0]);}
 if(view===4){at(0,.6);at(m,.4);rate=0;}
 if(view===5){at(0,.20,.70);at(m,.25,.60);rate=0;}
 if(view===6){const T=ticks[7]*dt;rate=.4/T;at(0,.2);at(m,.6+(f.index%3===0?0:f.index%3===1?-1e-10:1e-10));}
 if(view===7){fixedNormalizedIntervals=false;at(0,.4);at(Math.floor(m/2),.8,.97);at(m,.4);rate=.6+2*r();}
 if(view===8){at(0,.9);at(Math.floor(m/2),.14,.28);at(m,.82);rate=1+1.5*r();V=.7+1.2*r();}
 if(view===9){fixedClock=false;fixedEndpoints=false;sameMaterialPoint=false;at(0,.8);at(m,.1);rate=.7+r();}
 if(view===11){const sep=.38+.12*r(),half=.035+.035*r();intervals=intervals.map((p,i)=>copShareInterval(p.u,.33*sep*Math.sin(i/m*Math.PI*2+phi),half,sep));rate=.55+1.25*r();}
 if(view===10){intervals=intervals.map((p,i)=>{const s=.50+.24*Math.sin(i/m*Math.PI*2+phi),w=.025+.12*r();return {u:p.u,lo:Math.max(0,s-w),hi:Math.min(1,s+w)};});rate=.55+1.1*r();}
 // Transform share by swapping foot roles on alternate fixtures; geometry,
 // all profile parameters and clock remain the same for baseline/candidate.
 if(f.index%2)intervals=intervals.map(p=>({u:p.u,lo:1-p.hi,hi:1-p.lo}));
 return {intervals,rate,dt,ticks,V,A,p0,p1,v0,v1,a0,a1,bubble,fixedNormalizedIntervals,fixedClock,sameMaterialPoint,fixedEndpoints};
}
function evaluate({mode},fixture){
 if(![0,1,2,3,4,5].includes(mode)||!Number.isSafeInteger(fixture.seed)||!Number.isInteger(fixture.index)||![0,1].includes(fixture.family))return {ok:false,loss:1e9};
 const rows=Array.from({length:12},(_,view)=>{
  const f=makeFixture(fixture,view),ref=search(f,0),trial=mode?search(f,mode):ref;
  let falsePass=0,falseReject=0,mismatch=0;for(let i=0;i<ref.rows.length;i++){
   falsePass+=Number(trial.rows[i].kind==='pass'&&ref.rows[i].kind!=='pass');falseReject+=Number(trial.rows[i].kind==='reject'&&ref.rows[i].kind!=='reject');mismatch+=Number(trial.rows[i].kind!==ref.rows[i].kind);
  }
  const maxWitnessViolation=Math.max(0,...trial.rows.map(x=>x.witnessViolation??0));
  return {view,oracleFirst:ref.first,trialFirst:trial.first,ticks:ref.rows.length,feasible:ref.rows.filter(x=>x.kind==='pass').map(x=>x.n),oracleKinds:ref.rows.map(x=>x.kind),trialKinds:trial.rows.map(x=>x.kind),falsePass,falseReject,mismatch:mismatch+Number(ref.first!==trial.first||maxWitnessViolation>EPS*4),maxWitnessViolation,oracleWork:ref.work,trialWork:trial.work,envelope:trial.envelope,minPVADuration:trial.minPVADuration};
 });
 const sum=k=>rows.reduce((a,b)=>a+b[k],0),work=(side,k)=>rows.reduce((a,b)=>a+b[side][k],0),ref=work('oracleWork','pvaSamples'),samples=work('trialWork','pvaSamples');
 // Work score tracks expensive point evaluations only; scalar interval
 // pairs, exact calls and separately measured wall time remain explicit.
 return {ok:sum('mismatch')===0,loss:samples/Math.max(1,ref),views:rows.length,durations:sum('ticks'),referencePvaSamples:ref,pvaSamples:samples,loadSteps:work('trialWork','loadSteps'),loadBackSteps:work('trialWork','loadBackSteps'),pairTests:work('trialWork','pairTests'),chordSamples:work('trialWork','chordSamples'),lowerTests:work('trialWork','lowerTests'),exactCalls:work('trialWork','exactCalls'),referenceExactCalls:work('oracleWork','exactCalls'),falsePass:sum('falsePass'),falseReject:sum('falseReject'),mismatches:sum('mismatch'),rows};
}
module.exports={evaluate,loadReach,loadEnvelope,makeFixture,search,distanceBound,validClock,counts,copShareInterval};
