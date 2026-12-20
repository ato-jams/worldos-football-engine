'use strict';
// Artificial COM projection with fixed force/velocity bounds and capture
// time constant. Coupled terminal position/capture, not a body solver.
const EPS=1e-8,add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),norm=a=>Math.hypot(...a);
const vec=v=>Array.isArray(v)&&v.length===2&&v.every(Number.isFinite)&&norm(v)<1e4;
function valid(f){
 return f&&Number.isInteger(f.n)&&f.n>=2&&f.n<=128&&[f.dt,f.height,f.g,f.mass,f.commandA,f.mu,f.normalUpper,f.dragUpper,f.V].every(Number.isFinite)&&
 f.dt>=1e-4&&f.dt<=.1&&f.height>0&&f.height<5&&f.g>0&&f.g<=20&&f.mass>0&&f.commandA>=0&&f.mu>=0&&f.normalUpper>=0&&f.dragUpper>=0&&f.V>=0&&
 f.commandA<1e4&&f.dragUpper<1e4&&f.V<1e4&&vec(f.p)&&vec(f.v)&&vec(f.center)&&vec(f.half)&&f.half.every(x=>x>0)&&
 Array.isArray(f.axes)&&f.axes.length===2&&f.axes.every(vec)&&Math.abs(norm(f.axes[0])-1)<1e-10&&Math.abs(norm(f.axes[1])-1)<1e-10&&Math.abs(dot(f.axes[0],f.axes[1]))<1e-10;
}
const premiseKeys=['actualState','fixedClock','fixedHorizon','trapezoidalUpdate','knownForceBound','knownDragBound','knownSpeedBound','fixedSupportRegion','fixedCaptureHeight','sameProxy'];
function premises(f){return premiseKeys.every(k=>f[k]===true);}
function accelBound(f){return Math.min(f.commandA,f.mu*f.normalUpper/f.mass)+f.dragUpper;}
const tau=f=>Math.sqrt(Math.max(.35,f.height)/f.g);
const tol=(...x)=>EPS*Math.max(1,...x.map(Math.abs));
function sumAbs(first,step,n){
 if(step<0){first+=step*(n-1);step=-step;}
 if(step===0)return n*Math.abs(first);
 const q=Math.max(0,Math.min(n,Math.ceil(-first/step)));
 const sum=n*first+step*n*(n-1)/2,neg=q*first+step*q*(q-1)/2;
 return Math.max(0,sum-2*neg);
}
// k=1..n terms of the nondecreasing clipped velocity upper envelope.
function clippedSum(v,h,V,n){
 if(n<=0)return 0;if(h===0)return n*Math.min(V,v);
 const q=Math.max(0,Math.min(n,Math.floor((V-v)/h)));
 return q*v+h*q*(q+1)/2+(n-q)*V;
}
function scalarOuter(p,v,A,V,dt,n,t,wp,wc){
 const T=n*dt,ws=wp+wc,center=ws*(p+T*v)+wc*t*v;
 const radius=A*dt*sumAbs(ws*.5*dt+wc*t,ws*dt,n);
 const h=A*dt,loN=Math.max(-V,v-n*h),hiN=Math.min(V,v+n*h);
 const sumLo=-clippedSum(-v,h,V,n-1),sumHi=clippedSum(v,h,V,n-1);
 // Trapezoidal update in terms of sampled velocities. Dropping coupling
 // between the individual velocity intervals gives another valid outer bound.
 const k=ws*dt,j=ws*dt/2+wc*t,base=ws*(p+dt*v/2);
 const minVel=base+k*(k>=0?sumLo:sumHi)+j*(j>=0?loN:hiN),maxVel=base+k*(k>=0?sumHi:sumLo)+j*(j>=0?hiN:loN);
 return {lo:Math.max(center-radius,minVel),hi:Math.min(center+radius,maxVel),radius};
}
function certify(f,mode=2){
 if(![1,2].includes(mode)||!valid(f))return {kind:'exact',reason:'not-screened',axesChecked:0,projections:0};
 if(!premises(f))return {kind:'exact',reason:'unknown-premise',axesChecked:0,projections:0};
 const rawA=accelBound(f),t=tau(f),T=f.n*f.dt;
 if(!Number.isFinite(rawA)||!Number.isFinite(t))return {kind:'exact',reason:'nonfinite-bound',axesChecked:0,projections:0};
 let checks=0;
 for(let i=0;i<2;i++){
  const d=f.axes[i],p=dot(f.p,d),v=dot(f.v,d),c=dot(f.center,d),pad=8*tol(p,v,rawA,f.V,c,f.half[i],T*f.V),A=rawA+pad,V=f.V+pad,h=f.half[i]+pad;
  if(Math.abs(v)>V+tol(v,V))return {kind:'reject',reason:'initial-speed',axesChecked:i+1,projections:checks};
  // Mixed weights are normals to the discrete position/capture generators
  // at a few fixed time-to-go samples; not claiming complete separation.
  const ws=[[1,0],[0,1]];
  if(mode===2){ws.push([-1,1]);for(const k of [T*.25,T*.5,T*.75,T])ws.push([t+k,-k]);}
  for(const [wp,wc] of ws){
   checks++;const out=scalarOuter(p,v,A,V,f.dt,f.n,t,wp,wc),center=(wp+wc)*c,rad=(Math.abs(wp)+Math.abs(wc))*h,lo=center-rad,hi=center+rad;
   const margin=tol(lo,hi,out.lo,out.hi,out.radius)*(1+Math.abs(wp)+Math.abs(wc));
   if(out.lo>hi+margin||out.hi<lo-margin)return {kind:'reject',reason:wp===0||wc===0?'individual-projection':'coupled-projection',axesChecked:i+1,projections:checks,weights:[wp,wc]};
  }
 }
 return {kind:'exact',reason:'inconclusive',axesChecked:2,projections:checks};
}
// Independent 2D convex-set propagation in (position, velocity). Each
// step: affine trapezoidal update, Minkowski sum with a bounded force/
// acceleration segment, then clip to actual sampled velocity cap.
// This solves the relaxed one-direction reachability exactly in real
// arithmetic; it does not use the scalar support-function formulas.
const cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
function hull(points){
 const s=points.slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]),q=s.filter((p,i)=>!i||p[0]!==s[i-1][0]||p[1]!==s[i-1][1]);
 if(q.length<=2)return q;
 function chain(ps){let out=[];for(const p of ps){while(out.length>=2&&cross(out[out.length-2],out[out.length-1],p)<=0)out.pop();out.push(p);}return out;}
 const lo=chain(q),hi=chain(q.slice().reverse());return lo.slice(0,-1).concat(hi.slice(0,-1));
}
function clip(poly,axis,max,sign=1){
 if(!poly.length)return [];
 const out=[];
 for(let j=0;j<poly.length;j++){
  const a=poly[(j+poly.length-1)%poly.length],b=poly[j],fa=sign*a[axis]-max,fb=sign*b[axis]-max,ia=fa<=0,ib=fb<=0;
  if(ia!==ib){const t=fa/(fa-fb);out.push(add(a,mul(sub(b,a),t)));}
  if(ib)out.push(b);
 }
 return hull(out);
}
function polyReach(p,v,A,V,dt,n){
 if(Math.abs(v)>V)return {poly:[],samples:0};
 let poly=[[p,v]],samples=0;
 for(let k=0;k<n;k++){
  const points=[];for(const [x,w] of poly)for(const a of [-A,A])points.push([x+w*dt+.5*a*dt*dt,w+a*dt]);
  poly=clip(clip(hull(points),1,V),1,V,-1);samples++;
  if(!poly.length)break;
 }
 return {poly,samples};
}
function containsBox(poly,t,c,h){
 if(h<0)return false;
 let q=poly.map(([p,v])=>[p,p+t*v]);
 for(let i=0;i<2&&q.length;i++){q=clip(q,i,c+h);q=clip(q,i,-(c-h),-1);}
 return q.length>0;
}
function directionOracle(p,v,A,V,dt,n,t,c,h){
 // Strict possible if a slightly shrunken target intersects a reach set
 // with conservative caps. Strict impossible only when expanded doesn't.
 const boundTol=tol(p,v,A,V,c,h),pad=2*boundTol;
 const tight=polyReach(p,v,Math.max(0,A-pad),Math.max(0,V-pad),dt,n);
 if(containsBox(tight.poly,t,c,h-pad))return {kind:'pass',samples:tight.samples};
 const wide=polyReach(p,v,A+pad,V+pad,dt,n);
 return {kind:containsBox(wide.poly,t,c,h+pad)?'unknown':'reject',samples:tight.samples+wide.samples};
}
function exact(f){
 if(!valid(f))return {kind:'unknown',samples:0,axes:[]};
 const A=accelBound(f),t=tau(f);
 if(!Number.isFinite(A)||!Number.isFinite(t))return {kind:'unknown',samples:0,axes:[]};
 const axes=f.axes.map((d,i)=>directionOracle(dot(f.p,d),dot(f.v,d),A,f.V,f.dt,f.n,t,dot(f.center,d),f.half[i]));
 return {kind:axes.some(x=>x.kind==='reject')?'reject':axes.every(x=>x.kind==='pass')?'pass':'unknown',samples:axes.reduce((s,x)=>s+x.samples,0),axes};
}
function pipeline(f,mode){
 const cert=certify(f,mode);return cert.kind==='reject'?{kind:'reject',samples:0,actualCalls:0,cert}:{...exact(f),actualCalls:1,cert};
}
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function makeFixture(f,view){
 const r=random((f.seed+Math.imul(view+1,101093))>>>0),angle=(r()-.5)*2*Math.PI,axes=[[Math.cos(angle),Math.sin(angle)],[-Math.sin(angle),Math.cos(angle)]],origin=[(r()-.5)*2,(r()-.5)*2],world=(x,y)=>add(origin,add(mul(axes[0],x),mul(axes[1],y))),vel=(x,y)=>add(mul(axes[0],x),mul(axes[1],y));
 const dt=[1/120,1/240,1/480][f.index%3],n=24+Math.floor(r()*42),T=n*dt,height=.55+.4*r(),g=9.81,t=Math.sqrt(height/g),baseA=.8+4*r(),R=.5*baseA*T*T,sgn=(f.index+view)%2?1:-1;
 let cx=0,cy=0,hx=.16*R,hy=.2*R,vx=0,vy=0,V=5*baseA*T,A=baseA,unknown=false,drag=0,forceLimited=false;
 if(view===1){cx=sgn*1.4*R;hx=.08*R;}
 if(view===2){vx=sgn*2.5*baseA*T;cx=vx*T;hx=.04*R;}
 if(view===3){cx=sgn*.8*R;hx=.012*R;}
 if(view===4){V=.15*baseA*T;cx=sgn*.65*R;hx=.02*R;}
 if(view===5){A=0;cx=hx+(f.index%3===0?0:f.index%3===1?-1e-12:1e-12);}
 if(view===6){cx=sgn*1.6*R;unknown=true;}
 if(view===7){vx=sgn*baseA*T*1.15;cx=vx*T*.7;hx=.014*R;}
 if(view===8){vx=sgn*.15*baseA*T;const a=sgn*.22*baseA,p=vx*T+.5*a*T*T,c=p+t*(vx+a*T);cx=(p+c)/2;hx=Math.abs(c-p)/2+.03*R;}
 if(view===9){drag=.2*baseA;forceLimited=true;cx=sgn*.13*R;hx=.12*R;}
 if(view===10){cy=sgn*.83*R;hy=.014*R;}
 if(view===11){vx=sgn*baseA*T;V=.5*baseA*T;cx=vx*T;}
 if(view===12){cx=sgn*.7*R;hx=.012*R;vx=sgn*.05*baseA*T;forceLimited=true;}
 if(view===13){cy=sgn*1.6*R;hy=.02*R;}
 const mass=60+20*r(),mu=.5,commandA=forceLimited?(A-drag)*1.4:A-drag,normalUpper=forceLimited?(A-drag)*mass/mu:(A-drag+1)*mass/mu;
 return {p:origin,v:vel(vx,vy),center:world(cx,cy),axes,half:[hx,hy],n,dt,height,g,mass,mu,commandA,normalUpper,dragUpper:drag,V,
  actualState:true,fixedClock:true,fixedHorizon:true,trapezoidalUpdate:true,knownForceBound:true,knownDragBound:true,knownSpeedBound:true,fixedSupportRegion:true,fixedCaptureHeight:!unknown,sameProxy:true};
}
function evaluate({mode},fixture){
 if(![0,1,2].includes(mode)||!Number.isSafeInteger(fixture.seed)||!Number.isInteger(fixture.index))return {ok:false,loss:1e9};
 const rows=Array.from({length:14},(_,view)=>{
  const f=makeFixture(fixture,view),ref=exact(f),trial=pipeline(f,mode);
  return {view,oracle:ref.kind,axes:ref.axes,trial:trial.kind,oracleSamples:ref.samples,trialSamples:trial.samples,actualCalls:trial.actualCalls,cert:trial.cert,
   falseReject:Number(trial.kind==='reject'&&ref.kind!=='reject'),falsePass:Number(trial.kind==='pass'&&ref.kind!=='pass'),mismatch:Number(trial.kind!==ref.kind)};
 });
 const sum=k=>rows.reduce((a,b)=>a+b[k],0),calls=sum('actualCalls');
 return {ok:sum('mismatch')===0,loss:calls/rows.length,views:rows.length,exactCalls:calls,savedCalls:rows.length-calls,exactSamples:sum('trialSamples'),referenceSamples:sum('oracleSamples'),
  falseReject:sum('falseReject'),falsePass:sum('falsePass'),mismatches:sum('mismatch'),rows};
}
module.exports={evaluate,exact,certify,pipeline,makeFixture,accelBound,tau,sumAbs,scalarOuter,polyReach,directionOracle};
