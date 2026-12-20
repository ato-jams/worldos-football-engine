'use strict';
// Artificial discrete reachable-displacement certificate, before constructing
// any candidate trajectory. No private engine paths or human limits.
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),dot=(a,b)=>a.reduce((z,x,i)=>z+x*b[i],0),norm=a=>Math.hypot(...a);
const v3=v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite);
const TOL=1e-7;
function valid(f){
 return f&&Number.isInteger(f.n)&&f.n>=3&&f.n<=4096&&Number.isFinite(f.dt)&&f.dt>=1e-4&&f.dt<=.1&&
 [f.A,f.V].every(x=>Number.isFinite(x)&&x>0&&x<=1e4)&&[f.x0,f.xN,f.v0,f.vN].every(v3)&&
 [f.x0,f.xN,f.v0,f.vN].every(v=>norm(v)<=1e6);
}
const sumInt=(lo,hi)=>(hi-lo+1)*(lo+hi)/2;
// Sum min(cap, initial + step*k) on inclusive integer k interval, O(1).
// A floating split one slot off affects only a value near the intersection;
// certificate's relative residual allowance covers this error.
function cappedInc(initial,step,cap,lo,hi){
 if(lo>hi)return 0;
 const r=Math.max(lo-1,Math.min(hi,Math.floor((cap-initial)/step)));
 return (r>=lo?(r-lo+1)*initial+step*sumInt(lo,r):0)+(hi-r)*cap;
}
function projectedUpper(p0,pN,h,V,n){
 const i=Math.max(0,Math.min(n,Math.floor((pN-p0+n*h)/(2*h))));
 // first lower line increases with k, second increases with n-k
 return cappedInc(p0,h,V,1,i)+cappedInc(pN,h,V,0,n-i-1);
}
function guardTol(...xs){return TOL*Math.max(1,...xs.map(Math.abs));}
function certify(f,mode=2){
 if(!valid(f)||!Number.isInteger(mode)||mode<0||mode>2||mode===0)return {kind:'exact',reason:'not-screened',axes:0};
 // If input contract cannot guarantee boundaries/clock, necessary conditions
 // for a different boundary would be irrelevant. They never reject here.
 if(f.fixedClock!==true||f.fixedEntry!==true||f.fixedExit!==true||f.sameMaterialPoint!==true)return {kind:'exact',reason:'unknown-boundary',axes:0};
 const {n,dt,A,V,v0,vN}=f,D=sub(f.xN,f.x0),T=n*dt;
 // Conservative expansion of physical caps by oracle comparison tolerance.
 const vc=V+guardTol(V),hc=(A+guardTol(A))*dt;
 const R=sub(mul(D,1/dt),add(mul(v0,(n-1)/2),mul(vN,(n+1)/2)));
 const strict=(a,b)=>a>b+guardTol(a,b);
 if(strict(norm(v0),vc)||strict(norm(vN),vc))return {kind:'reject',reason:'endpoint-speed',axes:0};
 if(strict(norm(sub(vN,v0)),n*hc))return {kind:'reject',reason:'endpoint-velocity-change',axes:0};
 if(strict(norm(D),T*vc))return {kind:'reject',reason:'distance-speed-budget',axes:0};
 if(strict(norm(R),hc*Math.floor(n*n/4)))return {kind:'reject',reason:'centered-acceleration-moment',axes:0};
 if(mode===1)return {kind:'exact',reason:'inconclusive',axes:0};
 let axes=0;
 // Rotation/reflection-equivariant axes derived from input vectors only.
 for(const d of [D,R,sub(vN,v0),add(vN,v0),v0,vN]){
  const l=norm(d);if(l<1e-10)continue;
  const u=mul(d,1/l),p0=dot(v0,u),pN=dot(vN,u),dist=dot(D,u);
  axes++;
  const upper=dt*projectedUpper(p0,pN,hc,vc,n),lower=-dt*projectedUpper(-p0,-pN,hc,vc,n);
  if(strict(dist,upper)||strict(lower,dist))return {kind:'reject',reason:'projected-velocity-envelope',axes};
 }
 return {kind:'exact',reason:'inconclusive',axes};
}
// Independent finite-difference oracle for one candidate trajectory.
// Generate positions by explicit integer polynomial sums; then reconstruct
// speed and acceleration independently from the actual point samples.
// This is a counterfactual synthetic candidate family, not a body model.
function exact(f){
 if(!valid(f))return {kind:'unknown',samples:0,maxV:0,maxA:0,endpointError:0};
 const {n,dt,V,A,v0,vN,x0,xN}=f,D=sub(xN,x0),dv=sub(vN,v0);
 const need=sub(mul(D,1/dt),add(mul(v0,(n-1)/2),mul(vN,(n+1)/2)));
 const S=n*(n*n-1)/6,coef=mul(need,1/S);
 let prev=x0,lastV=v0,maxV=norm(v0),maxA=0;
 for(let k=1;k<=n;k++){
  const t=k*(k+1)/2,q=k*(k+1)*(2*k+1)/6;
  const x=add(x0,mul(add(add(mul(v0,k),mul(dv,t/n)),mul(coef,n*t-q)),dt));
  const vel=mul(sub(x,prev),1/dt),acc=mul(sub(vel,lastV),1/dt);
  maxV=Math.max(maxV,norm(vel));maxA=Math.max(maxA,norm(acc));
  prev=x;lastV=vel;
 }
 const endpointError=Math.max(norm(sub(prev,xN)),norm(sub(lastV,vN)));
 if(![maxV,maxA,endpointError].every(Number.isFinite)||endpointError>guardTol(norm(vN),norm(xN)))return {kind:'unknown',samples:n,maxV,maxA,endpointError};
 const speedDiff=maxV-V,accDiff=maxA-A,tv=guardTol(V),ta=guardTol(A);
 const kind=speedDiff>tv||accDiff>ta?'reject':speedDiff>=-tv||accDiff>=-ta?'unknown':'pass';
 return {kind,samples:n,maxV,maxA,endpointError};
}
function pipeline(f,mode){
 const cert=certify(f,mode);
 if(cert.kind==='reject')return {kind:'reject',actualCalls:0,samples:0,cert};
 const result=exact(f);return {...result,actualCalls:1,cert};
}
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function unit(r){const z=r()*2-1,a=r()*Math.PI*2,s=Math.sqrt(1-z*z);return [s*Math.cos(a),s*Math.sin(a),z];}
function makeFixture(f,view){
 const r=random((f.seed+Math.imul(view+1,85093))>>>0),n=36+Math.floor(r()*125),dt=r()<.5?1/240:1/480,T=n*dt,V=1.2+1.4*r(),u=unit(r),w=unit(r),x0=mul(unit(r),3*r());
 let A=V/T*(1.8+3*r()),v0=mul(u,.24*V),vN=add(mul(u,.27*V),mul(w,.08*V)),D=mul(add(mul(v0,(n-1)/2),mul(vN,(n+1)/2)),dt),fixedClock=true,fixedEntry=true,fixedExit=true,sameMaterialPoint=true;
 if(view===0){D=add(D,mul(w,A*T*T*.015));} // easy feasible
 if(view===1){A=V/T*1.5;v0=mul(u,.05*V);vN=mul(u,.05*V);D=mul(u,.55*T*V);} // moment or speed reject
 if(view===2){v0=mul(u,-.85*V);vN=mul(u,.85*V);A=V/T*.6;D=[0,0,0];} // delta-v reject
 if(view===3){D=mul(u,T*V*1.12);} // speed-distance reject
 if(view===4||view===5){
  // Generate a clipped velocity envelope boundary analytically by discrete sum
  // (not calling the candidate closed-form expression). Moment alone cannot
  // reject a slightly over-speed-capped envelope if clipping is active.
  A=V/T*(1.8+r());v0=mul(u,.30*V);vN=mul(u,.34*V);
  let upper=0;for(let k=1;k<=n;k++)upper+=Math.min(V,.30*V+k*A*dt,.34*V+(n-k)*A*dt);
  const target=view===4?upper*dt+.025*T*V:upper*dt+(f.index%3===0?0:f.index%3===1?-1e-11:1e-11);
  D=mul(u,target);
 }
 if(view===6){v0=mul(u,V);vN=v0;D=mul(v0,T);}// exact tangent to speed cap
 if(view===7){D=mul(u,T*V*1.4);fixedExit=false;} // unknown boundary -> exact
 if(view===8){D=add(D,mul(w,A*T*T*.23));} // near moment bound; exact family may fail
 if(view===9){v0=mul(u,V*1.03);vN=mul(w,.2*V);D=mul(u,T*.6*V);}
 return {n,dt,A,V,x0,xN:add(x0,D),v0,vN,fixedClock,fixedEntry,fixedExit,sameMaterialPoint};
}
function evaluate({mode},fixture){
 if(![0,1,2].includes(mode)||!Number.isSafeInteger(fixture.seed)||!Number.isInteger(fixture.index))return {ok:false,loss:1e9};
 const rows=Array.from({length:10},(_,view)=>{
  const f=makeFixture(fixture,view),oracle=exact(f),trial=pipeline(f,mode);
  return {view,oracle:oracle.kind,trial:trial.kind,oracleSamples:oracle.samples,trialSamples:trial.samples,actualCalls:trial.actualCalls,cert:trial.cert,oracleMaxV:oracle.maxV,oracleMaxA:oracle.maxA,
   falseReject:Number(trial.kind==='reject'&&oracle.kind!=='reject'),falsePass:Number(trial.kind==='pass'&&oracle.kind!=='pass'),mismatch:Number(trial.kind!==oracle.kind)};
 });
 const sum=k=>rows.reduce((a,b)=>a+b[k],0),calls=sum('actualCalls');
 return {ok:sum('mismatch')===0,loss:calls/rows.length,views:rows.length,exactCalls:calls,savedCalls:rows.length-calls,exactSamples:sum('trialSamples'),referenceSamples:sum('oracleSamples'),
  falseReject:sum('falseReject'),falsePass:sum('falsePass'),mismatches:sum('mismatch'),rows};
}
module.exports={evaluate,exact,certify,pipeline,makeFixture,projectedUpper};
