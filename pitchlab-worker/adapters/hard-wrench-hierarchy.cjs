'use strict';
// Public artificial pressure geometry only: fixed coplanar patches,
// positive normal force, prescribed zero roll/pitch moment, common
// isotropic Coulomb friction and aggregate actuator cap. Not a fall model.
const E=1e-9,U=1e-8,add=(a,b)=>[a[0]+b[0],a[1]+b[1]],sub=(a,b)=>[a[0]-b[0],a[1]-b[1]],mul=(a,k)=>[a[0]*k,a[1]*k],dot=(a,b)=>a[0]*b[0]+a[1]*b[1],cross=(a,b)=>a[0]*b[1]-a[1]*b[0],norm=a=>Math.hypot(...a),clamp=(x,l,h)=>Math.max(l,Math.min(h,x));
const vec=a=>Array.isArray(a)&&a.length===2&&a.every(Number.isFinite)&&norm(a)<1e4;
const range=a=>Array.isArray(a)&&a.length===2&&a.every(Number.isFinite)&&a[0]>=0&&a[1]<=1&&a[0]<=a[1];
const counts=()=>({pairs:0,hulls:0,clipVertices:0,edgeVisits:0,witnessTrials:0,forceChecks:0,solveCalls:0,reused:0});
function hull(labels){
 const p=labels.slice().sort((a,b)=>a.p[0]-b.p[0]||a.p[1]-b.p[1]).filter((x,i,s)=>i===0||x.p[0]!==s[i-1].p[0]||x.p[1]!==s[i-1].p[1]);
 if(p.length<=2)return p;
 const chain=a=>{const q=[];for(const v of a){while(q.length>=2&&cross(sub(q.at(-1).p,q.at(-2).p),sub(v.p,q.at(-1).p))<=0)q.pop();q.push(v);}return q;};
 return chain(p).slice(0,-1).concat(chain(p.slice().reverse()).slice(0,-1));
}
function closestSeg(p,a,b){const d=sub(b,a),d2=dot(d,d);return d2?add(a,mul(d,clamp(dot(sub(p,a),d)/d2,0,1))):a;}
function contains(poly,p,tol=U){
 if(!poly.length)return false;if(poly.length===1)return norm(sub(p,poly[0]))<=tol;
 if(poly.length===2)return norm(sub(p,closestSeg(p,...poly)))<=tol;
 return poly.every((v,i)=>{const e=sub(poly[(i+1)%poly.length],v);return cross(e,sub(p,v))>=-tol*norm(e);});
}
function onPlanes(planes,p,tol=U){return planes.every(q=>dot(q.n,p)<=q.b+tol);}
function prepare(f){
 if(!f||!Number.isFinite(f.N)||f.N<0)return null;
 // Nonnegative normal + finite Coulomb cap implies horizontal zero at
 // N=0. CoP/normalized share is undefined, not a reused numeric value.
 if(f.N===0&&Number.isFinite(f.mu)&&f.mu>=0)return {kind:'zero',f};
 if(![f.N,f.h,f.mu,f.actuator,f.rate,f.dt].every(Number.isFinite)||f.N<=1e-7||f.N>1e6||f.h<.01||f.h>10||f.mu<0||f.mu>10||f.actuator<0||f.actuator>1e6||f.rate<0||f.rate>1e4||f.dt<=0||f.dt>1||!vec(f.com)||!vec(f.requested)||!range(f.scheduled)||!Array.isArray(f.caps)||f.caps.length!==2||!f.caps.every(x=>Number.isFinite(x)&&x>=0&&x<=1e6)||!Array.isArray(f.patches)||f.patches.length!==2||!f.patches.every(p=>Array.isArray(p)&&p.length<=16&&p.every(vec))||!Array.isArray(f.planes)||f.planes.length>16||!f.planes.every(p=>p&&vec(p.n)&&norm(p.n)>1e-7&&vec(p.anchor))||![true,false].includes(f.previousPositiveNormal)||f.previousPositiveNormal&&!(Number.isFinite(f.previousShare)&&f.previousShare>=0&&f.previousShare<=1)||![f.sameMomentReference,f.fixedCoplanar,f.zeroHorizontalMoment,f.commonMu,f.independentPressureShear,f.knownLoadCaps,f.knownSlewHistory].every(x=>x===true))return null;
 // Work relative to COM, avoid world-translation loss. Keep degeneracy
 // in actual contact sets, including no vertices, a point and a segment.
 const patches=f.patches.map(p=>hull(p.map(v=>({p:sub(v,f.com)}))).map(v=>v.p));
 const planes=f.planes.map(p=>{const n=mul(p.n,1/norm(p.n));return {n,b:dot(n,sub(p.anchor,f.com))};});
 const target=mul(f.requested,-f.h/f.N),R=f.h*Math.min(f.mu,f.actuator/f.N);
 return {kind:'positive',f,patches,planes,target,R};
}
// Physical share interval at requested N; no control deadline in this.
// With no preceding positive normal, normalized-share slew cannot be
// applied across zero; flag that premise rather than inventing a share.
function physicalRange(c,N,broad=false){
 const f=c.f;let lo=0,hi=1;
 if(f.previousPositiveNormal){lo=Math.max(lo,f.previousShare-f.rate*f.dt);hi=Math.min(hi,f.previousShare+f.rate*f.dt);}
 if(!c.patches[0].length||f.caps[0]===0)hi=Math.min(hi,0);if(!c.patches[1].length||f.caps[1]===0)lo=Math.max(lo,1);
 if(!broad){lo=Math.max(lo,1-f.caps[1]/N);hi=Math.min(hi,f.caps[0]/N);}
 return lo<=hi?[lo,hi]:lo-hi>U?null:undefined;
}
const intersect=(a,b)=>{if(a===null||b===null)return null;if(a===undefined||b===undefined)return undefined;const l=Math.max(a[0],b[0]),h=Math.min(a[1],b[1]);return l<=h?[l,h]:l-h>U?null:undefined;};
function pressureHull(c,r,work){
 if(!r)return [];const A=c.patches[0],B=c.patches[1],points=[];
 for(const a of r[0]===r[1]?[r[0]]:r){
  if(a===0){for(const b of B){work.pairs++;points.push({p:b,a,x:null,y:b});}}
  else if(a===1){for(const x of A){work.pairs++;points.push({p:x,a,x,y:null});}}
  else for(const x of A)for(const y of B){work.pairs++;points.push({p:add(mul(x,a),mul(y,1-a)),a,x,y});}
 }
 work.hulls++;return hull(points);
}
function clipPlane(poly,q,work){
 if(!poly.length)return [];const d=x=>dot(q.n,x)-q.b;work.clipVertices+=poly.length;
 if(poly.length===1)return d(poly[0])<=E?poly:[];
 const out=[];for(let i=0;i<poly.length;i++){
  const a=poly[i],b=poly[(i+1)%poly.length],x=d(a),y=d(b);if(x<=0)out.push(a);
  if((x<0&&y>0)||(x>0&&y<0))out.push(add(a,mul(sub(b,a),x/(x-y))));
 }
 // At exact tangency a roundoff-outside vertex is allowed only within
 // the declared tolerance, and all actual constraints are rechecked.
 if(!out.length){for(const x of poly)if(d(x)<=E)out.push(x);}
 return hull(out.map(p=>({p}))).map(v=>v.p);
}
function clipAll(poly,planes,work){for(const q of planes){poly=clipPlane(poly,q,work);if(!poly.length)break;}return poly;}
function closestPoly(poly,p){
 if(!poly.length)return null;if(contains(poly,p,E))return p;
 let best=null;for(let i=0;i<poly.length;i++){const x=closestSeg(p,poly[i],poly[(i+1)%poly.length]);if(!best||norm(sub(p,x))<norm(sub(p,best)))best=x;}return best;
}
// Enumerate all possible active boundaries for projection onto a convex
// polygon/segment/point intersected with a disk. Both radial-circle and
// clipped straight segments are necessary; the nearest point in the
// original poly need not lie in the disk.
function project(poly,target,R,work){
 if(!poly.length)return {kind:'empty',reason:'empty-pressure-geometry'};
 const nearest=closestPoly(poly,[0,0]);if(!nearest)return {kind:'unknown',reason:'nearest-unknown'};
 if(norm(nearest)>R+U)return {kind:'empty',reason:'disk-disjoint'};
 const points=[],accept=p=>vec(p)&&norm(p)<=R+U&&contains(poly,p,U),put=p=>{if(accept(p))points.push(p);};
 put(target);const v=norm(target);put(v>R&&v>0?mul(target,R/v):target);put(nearest);
 for(let i=0;i<poly.length;i++){
  work.edgeVisits++;const a=poly[i],b=poly[(i+1)%poly.length],d=sub(b,a),dd=dot(d,d);if(dd<=E*E){put(a);continue;}
  const t=-dot(a,d)/dd,p=add(a,mul(d,t)),delta=(R*R-dot(p,p))/dd;
  if(delta>=-E){const s=Math.sqrt(Math.max(0,delta)),lo=Math.max(0,t-s),hi=Math.min(1,t+s);if(lo<=hi+E)put(add(a,mul(d,clamp(dot(sub(target,a),d)/dd,lo,Math.max(lo,hi)))));}
 }
 if(!points.length)return {kind:'unknown',reason:'projection-numerical'};
 const p=points.reduce((a,b)=>norm(sub(a,target))<=norm(sub(b,target))?a:b);
 return {kind:'positive',point:p,reason:'projected'};
}
// Reconstruct pressure witness from convex combinations of labelled hull
// vertices, retaining BOTH sole center points and the actual load share.
// Do not require full-dimensional sole polygons.
function combine(labels,w){
 let a=0,X=[0,0],Y=[0,0],aw=0,bw=0;for(let i=0;i<labels.length;i++){const v=labels[i],q=w[i],wa=q*v.a,wb=q*(1-v.a);a+=wa;aw+=wa;bw+=wb;if(v.x)X=add(X,mul(v.x,wa));if(v.y)Y=add(Y,mul(v.y,wb));}
 return {share:a,centers:[aw>1e-14?mul(X,1/aw):null,bw>1e-14?mul(Y,1/bw):null]};
}
function witness(labels,p,work){
 if(!labels.length)return null;
 const tryWeights=(v,w)=>{work.witnessTrials++;if(w.some(x=>!Number.isFinite(x)||x < -U))return null;const u=w.map(x=>Math.max(0,x)),s=u.reduce((a,b)=>a+b,0);if(!s)return null;const q=u.map(x=>x/s),x=v.reduce((a,b,i)=>add(a,mul(b.p,q[i])),[0,0]);return norm(sub(x,p))<=U*4?combine(v,q):null;};
 if(labels.length===1)return tryWeights(labels,[1]);
 for(let i=0;i<labels.length;i++){
  const a=labels[i],b=labels[(i+1)%labels.length],d=sub(b.p,a.p),d2=dot(d,d),t=d2?clamp(dot(sub(p,a.p),d)/d2,0,1):0;
  const z=tryWeights([a,b],[1-t,t]);if(z)return z;
 }
 const a=labels[0];for(let j=1;j<labels.length-1;j++){
  const b=labels[j],d=labels[j+1],u=sub(b.p,a.p),v=sub(d.p,a.p),r=sub(p,a.p),z=cross(u,v);if(Math.abs(z)<1e-20)continue;
  const x=cross(r,v)/z,y=cross(u,r)/z,res=tryWeights([a,b,d],[1-x-y,x,y]);if(res)return res;
 }
 return null;
}
// Independent physical residuals based on original load, contact hulls,
// forces, requested moment, friction and actuator cap. For each foot the
// horizontal force is distributed proportional to its positive normal.
function verify(c,N,p,w,allowed,work){
 work.forceChecks++;if(!allowed||!w||!Number.isFinite(w.share))return null;
 const f=c.f,a=w.share,b=1-a,weights=[a,b],force=mul(p,-N/f.h),foot=weights.map((q,i)=>({normal:N*q,horizontal:mul(force,q),center:w.centers[i]}));
 let pressure=[0,0],patchError=0,missing=0;for(let i=0;i<2;i++){
  const k=foot[i],q=weights[i];if(q>1e-14){if(!k.center||!c.patches[i].length){missing=Math.max(missing,N*q);continue;}pressure=add(pressure,mul(k.center,q));if(!contains(c.patches[i],k.center,U*4))patchError=Math.max(patchError,norm(sub(k.center,closestPoly(c.patches[i],k.center))));}
 }
 const load=Math.max(0,allowed[0]-a,a-allowed[1],-a,a-1,...foot.map((x,i)=>(x.normal-f.caps[i])/Math.max(N,1))),friction=Math.max(0,norm(force)-f.mu*N,...foot.map(x=>norm(x.horizontal)-f.mu*x.normal)),actuator=Math.max(0,norm(force)-f.actuator),moment=norm(add(mul(pressure,N),mul(force,f.h))),cop=norm(sub(pressure,p)),sum=norm(sub(add(foot[0].horizontal,foot[1].horizontal),force)),normalSum=Math.abs(foot[0].normal+foot[1].normal-N),slew=f.previousPositiveNormal?Math.max(0,Math.abs(a-f.previousShare)-f.rate*f.dt):0;
 const tol=U*8,error={load,friction,actuator,moment,cop,patchError,missing,sum,normalSum,slew};
 const ok=load<=tol&&friction<=tol*Math.max(1,N)&&actuator<=tol*Math.max(1,N)&&moment<=tol*Math.max(1,N)&&cop<=tol&&patchError<=tol&&missing<=tol*Math.max(1,N)&&sum<=tol*Math.max(1,N)&&normalSum<=tol*Math.max(1,N)&&slew<=tol;
 // No world origin subtraction when summing forces. Centers reported in
 // COM-relative coordinates; consumers must add reference COM themselves.
 return {ok,force,normal:N,share:a,cop:p,foot,error};
}
function solve(c,r,planes,R,target,work,cache,N=c.f.N){
 work.solveCalls++;if(r===undefined)return {kind:'unknown',reason:'load-interval-roundoff'};if(!r)return {kind:'empty',reason:'load-interval-empty'};
 const key=JSON.stringify(r);let labels=cache?.get(key);if(!labels){labels=pressureHull(c,r,work);if(cache)cache.set(key,labels);}else work.reused++;
 const poly=clipAll(labels.map(v=>v.p),planes,work),q=project(poly,target,R,work);if(q.kind!=='positive')return q;
 const w=witness(labels,q.point,work),actual=verify(c,N,q.point,w,r,work);
 if(!actual?.ok||!onPlanes(planes,q.point,U*4))return {kind:'unknown',reason:'witness-uncertain'};
 return {...q,witness:w,actual,range:r};
}
// Prove impossibility for all positive normal forces ONLY in the stated
// static model (fixed contact patches, horizontal moment, history).
// Positive but smaller N may remove the absolute force/normal-cap limits.
// At broad load share used as N -> 0+, retain zero cap and noncontact.
function reviewLowerNormal(c,work){
 const broad=physicalRange(c,1,true);if(broad===undefined)return {kind:'unknown',reason:'broad-share-roundoff'};if(!broad)return {kind:'all-positive-empty',reason:'history-or-contact-share'};
 const radius=c.f.actuator===0?0:c.f.h*c.f.mu,labels=pressureHull(c,broad,work),p=project(labels.map(v=>v.p),[0,0],radius,work);
 if(p.kind==='empty')return {kind:'all-positive-empty',reason:'friction-or-zero-actuator-disjoint'};
 if(p.kind!=='positive')return {kind:'unknown',reason:'broad-projection'};
 const w=witness(labels,p.point,work);if(!w)return {kind:'unknown',reason:'broad-witness'};
 const a=w.share,weights=[a,1-a];let maxN=c.f.N*.5;
 for(let i=0;i<2;i++)if(weights[i]>1e-14)maxN=Math.min(maxN,.9*c.f.caps[i]/weights[i]);
 const dist=norm(p.point);if(dist>1e-14)maxN=Math.min(maxN,.9*c.f.actuator*c.f.h/dist);
 if(maxN<=1e-7||!Number.isFinite(maxN))return {kind:'unknown',reason:'small-normal-scale'};
 const r=physicalRange(c,maxN),actual=verify(c,maxN,p.point,w,r,work);
 return actual?.ok?{kind:'lower-positive-witness',requestedNormal:c.f.N,normal:maxN,actual}:{kind:'unknown',reason:'lower-normal-witness'};
}
function output(kind,reason,work,extra={}){return {kind,reason,hard:'unknown',joint:'unknown',deadline:'unknown',capture:'unknown',wrench:null,lowerNormal:null,history:null,...extra,work};}
function run(f,mode=0){
 const work=counts(),c=prepare(f);if(!c||![0,1,2,3,4].includes(mode))return output('unknown','unknown-model-premise',work);
 if(c.kind==='zero')return output('zero','zero-normal-no-share-or-cop',work,{hard:'zero',joint:'not-evaluated',deadline:'not-evaluated',capture:'not-evaluated',wrench:{normal:0,force:[0,0],share:null,cop:null},history:'undefined-at-zero'});
 const hist=f.previousPositiveNormal?'slew-from-positive':'no-normalized-share-history',h=physicalRange(c,f.N),sched=intersect(h,f.scheduled),cache=mode===1||mode===3||mode===4?new Map():null;
 const solveAt=(r,planes)=>solve(c,r,planes,c.R,c.target,work,cache),hard=solveAt(h,[]);
 if(hard.kind!=='positive')return output(hard.kind,hard.reason,work,{hard:hard.kind,joint:hard.kind==='empty'?'empty':'unknown',deadline:hard.kind==='empty'?'empty':'unknown',capture:hard.kind==='empty'?'empty':'unknown',lowerNormal:hard.kind==='empty'?reviewLowerNormal(c,work):null,history:hist});
 const compatible=(solution,r,planes)=>solution?.kind==='positive'&&r&&solution.witness.share>=r[0]&&solution.witness.share<=r[1]&&onPlanes(planes,solution.point,0);
 const rerun=(solution,r,planes)=>{if(compatible(solution,r,planes)){work.reused++;return solution;}return solveAt(r,planes);};
 let joint,deadline,capture;
 if(mode<2){deadline=solveAt(sched,[]);capture=solveAt(h,c.planes);joint=solveAt(sched,c.planes);}
 else if(mode===2||mode===3){
  deadline=rerun(hard,sched,[]);capture=rerun(hard,h,c.planes);
  joint=compatible(deadline,sched,c.planes)?(work.reused++,deadline):rerun(capture,sched,c.planes);
 }else{
  joint=rerun(hard,sched,c.planes);
  if(joint.kind==='positive'){work.reused+=2;deadline=capture=joint;}
  else{deadline=rerun(hard,sched,[]);capture=rerun(hard,h,c.planes);}
 }
 const selected=joint.kind==='positive'?joint:hard;
 // Reused result's witness must satisfy the actual selected range and
 // original pressure equation; never let a shortcut act on unverified force.
 const r=joint.kind==='positive'?sched:h;
 // Canonical final share witness from the selected range, even if the
 // nearest point came from a wider region. A valid but different load
 // distribution is not silently treated as the same numerical output.
 let finalWitness=selected.witness;
 if(!selected.range||selected.range[0]!==r[0]||selected.range[1]!==r[1]){
  const key=JSON.stringify(r);let labels=cache?.get(key);if(!labels){labels=pressureHull(c,r,work);if(cache)cache.set(key,labels);}else work.reused++;
  finalWitness=witness(labels,selected.point,work);
 }
 const actual=verify(c,f.N,selected.point,finalWitness,r,work);
 if(!actual?.ok||joint.kind==='positive'&&!onPlanes(c.planes,selected.point,U*4))return output('unknown','final-witness',work,{history:hist});
 let reason='control-compatible';if(joint.kind!=='positive'){
  reason=joint.kind==='unknown'||deadline.kind==='unknown'||capture.kind==='unknown'?'control-unknown':deadline.kind==='empty'&&capture.kind==='empty'?'deadline-and-capture':deadline.kind==='empty'?'deadline':capture.kind==='empty'?'capture':'coupled-control-conflict';
 }
 return output('positive',reason,work,{hard:'positive',joint:joint.kind,deadline:deadline.kind,capture:capture.kind,wrench:actual,history:hist});
}
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function fixture(rec,view){
 const r=random((rec.seed+Math.imul(view+1,115277))>>>0),hold=rec.family===1,phi=(r()-.5)*2*Math.PI,sign=rec.index%2?-1:1,rotate=p=>[Math.cos(phi)*p[0]-Math.sin(phi)*sign*p[1],Math.sin(phi)*p[0]+Math.cos(phi)*sign*p[1]],shift=[6*(r()-.5),6*(r()-.5)],world=p=>add(rotate(p),shift);
 const N=400+700*r(),h=.5+.6*r(),points=hold?11:6;
 const patch=(x,y,k)=>Array.from({length:k},(_,i)=>[x+(.05+.02*r())*Math.cos(i/k*Math.PI*2),y+(.035+.02*r())*Math.sin(i/k*Math.PI*2)]);
 let f={N,h,mu:.18+.6*r(),actuator:N*(.4+.5*r()),caps:[N,N],rate:.8+2*r(),dt:hold?1/360:1/480,previousPositiveNormal:true,previousShare:.4+.2*r(),patches:[patch(-.18,-.03,points),patch(.18,.03,points)],com:[0,0],scheduled:[0,1],planes:[],requested:[N*.35*(r()-.5),N*.35*(r()-.5)],sameMomentReference:true,fixedCoplanar:true,zeroHorizontalMoment:true,commonMu:true,independentPressureShear:true,knownLoadCaps:true,knownSlewHistory:true};
 const plane=(n,b)=>({n,anchor:mul(n,b)}),put=(o)=>{f={...f,...o};};
 if(view===0)put({requested:[0,0]});
 if(view===1)f.scheduled=[0,.001];
 if(view===2)f.planes=[plane([1,0],-.6)];
 if(view===3)put({patches:[[[-.5,0]],[[.5,0]]],previousShare:.5,rate:100,dt:.01,scheduled:[.75,1],planes:[plane([-1,0],-.2)],mu:1.4,actuator:f.N*1.4});
 if(view===4)put({patches:[patch(.3,.08,points),patch(.6,.12,points)],mu:.02,previousShare:.5});
 if(view===5)put({patches:[patch(.08,0,points),patch(.18,0,points)],actuator:5,mu:.7,previousShare:.5});
 if(view===6)put({N:0,patches:[[],[]],previousShare:null,previousPositiveNormal:false});
 if(view===7)put({patches:[[],patch(.12,.04,points)],previousShare:.6});
 if(view===8)put({patches:[[],patch(0,0,points)],previousShare:null,previousPositiveNormal:false});
 if(view===9)put({patches:[[[-.1,0]],[[.1,0]]],previousShare:.5,rate:0,mu:0,actuator:0,requested:[0,0]});
 if(view===10)put({patches:[[[-.25,0],[-.15,0]],[[.15,0],[.25,0]]],previousShare:.5,rate:0,planes:[plane([1,0],0)]});
 if(view===11)put({caps:[N*.25,N*.25],previousShare:.5});
 if(view===12)put({fixedCoplanar:false});
 if(view===13)put({patches:[[],[]]});
 if(view===14)put({patches:[[[0,.2]],[[0,.2]]],previousShare:.5,rate:0,mu:.2/h,actuator:N});
 if(view===15)put({patches:[[[0,.2]],[[0,.2]]],previousShare:.5,rate:0,mu:(.2+1e-7*(rec.index%3-1))/h,actuator:N});
 if(view===16)put({scheduled:[Math.max(0,f.previousShare-.001),Math.min(1,f.previousShare+.001)],planes:[plane([1,0],.03),plane([0,1],.04)]});
 if(view===17)put({scheduled:[0,1],planes:[plane([1,0],.1)],requested:[-N*.12,0]});
 if(view===18)put({scheduled:[0,.001],planes:[plane([1,0],-.6)]});
 if(view===19)put({caps:[0,N],previousShare:null,previousPositiveNormal:false,patches:[patch(-.18,0,points),patch(.18,0,points)],actuator:0,mu:.8});
 if(view===20)put({caps:[0,N],previousShare:null,previousPositiveNormal:false,patches:[patch(-.18,0,points),patch(0,0,points)],actuator:0,mu:.8});
 if(view===21)put({rate:0,previousShare:.5,scheduled:[.5,.5],planes:[plane([1,0],.04)]});
 if(view===22)put({caps:[N,N*.4],previousPositiveNormal:false,previousShare:null,mu:.45,actuator:.45*N,scheduled:[.3,.5]});
 if(view===23)put({caps:[N,N*.4],previousPositiveNormal:false,previousShare:null,mu:.45,actuator:.45*N,scheduled:[.6,.75],planes:[plane([-1,0],.01),plane([0,1],.02)]});
 // Mirror both physical point/force system AND load identities.
 if(sign<0){f.patches=f.patches.slice().reverse();f.caps=f.caps.slice().reverse();if(f.previousPositiveNormal&&Number.isFinite(f.previousShare))f.previousShare=1-f.previousShare;f.scheduled=[1-f.scheduled[1],1-f.scheduled[0]];}
 f={...f,patches:f.patches.map(p=>p.map(world)),com:world(f.com),requested:rotate(f.requested),planes:f.planes.map(p=>({n:rotate(p.n),anchor:world(p.anchor)}))};
 return f;
}
function evaluate({mode},rec){
 if(![0,1,2,3,4].includes(mode)||!Number.isSafeInteger(rec.seed)||!Number.isInteger(rec.index)||![0,1].includes(rec.family))return {ok:false,loss:1e9};
 const rows=Array.from({length:24},(_,view)=>{
  const f=fixture(rec,view),ref=run(f,0),q=mode?run(f,mode):ref,compare=['kind','hard','joint','deadline','capture','reason','history'];
  const keys=['hard','joint','deadline','capture'];
  const falsePass=keys.reduce((a,k)=>a+Number(q[k]==='positive'&&ref[k]!=='positive'),0)+Number(q.lowerNormal?.kind==='lower-positive-witness'&&ref.lowerNormal?.kind!=='lower-positive-witness'),falseReject=keys.reduce((a,k)=>a+Number(q[k]==='empty'&&ref[k]!=='empty'),0)+Number(q.lowerNormal?.kind==='all-positive-empty'&&ref.lowerNormal?.kind!=='all-positive-empty');
  const pointError=q.wrench&&ref.wrench&&q.wrench.cop&&ref.wrench.cop?norm(sub(q.wrench.cop,ref.wrench.cop)):q.wrench?.cop===ref.wrench?.cop?0:1e9;
  const forceError=q.wrench&&ref.wrench?norm(sub(q.wrench.force,ref.wrench.force)):q.wrench===ref.wrench?0:1e9;
  const shareError=Number.isFinite(q.wrench?.share)&&Number.isFinite(ref.wrench?.share)?Math.abs(q.wrench.share-ref.wrench.share):q.wrench?.share===ref.wrench?.share?0:1e9;
  const weightedCenter=v=>v?.foot?.map(k=>k.center?mul(k.center,k.normal/v.normal):[0,0]);
  const qa=weightedCenter(q.wrench),ra=weightedCenter(ref.wrench),pressureError=qa&&ra?Math.max(...qa.map((v,i)=>norm(sub(v,ra[i])))):qa===ra?0:1e9;
  const lowerMismatch=Number(JSON.stringify(q.lowerNormal)!==JSON.stringify(ref.lowerNormal)),mismatch=Number(compare.some(k=>q[k]!==ref[k])||pointError>U*8||forceError>U*8*Math.max(1,f.N)||shareError>U*8||pressureError>U*8||lowerMismatch||q.wrench&&q.wrench.normal>0&&!q.wrench.ok);
  return {view,oracle:ref.kind,result:q.kind,hard:q.hard,joint:q.joint,deadline:q.deadline,capture:q.capture,reason:q.reason,normal:q.wrench?.normal??null,lowerNormal:q.lowerNormal?.kind??null,pointError,forceError,shareError,pressureError,falsePass,falseReject,mismatch,oracleWork:ref.work,trialWork:q.work,forceResiduals:q.wrench?.error??null,lowerResiduals:q.lowerNormal?.actual?.error??null};
 });
 const sum=k=>rows.reduce((a,b)=>a+b[k],0),work=(side,k)=>rows.reduce((a,b)=>a+b[side][k],0),base=work('oracleWork','pairs')+work('oracleWork','clipVertices')+work('oracleWork','edgeVisits')+work('oracleWork','witnessTrials'),cost=work('trialWork','pairs')+work('trialWork','clipVertices')+work('trialWork','edgeVisits')+work('trialWork','witnessTrials');
 return {ok:sum('mismatch')===0,loss:cost/Math.max(1,base),views:rows.length,falsePass:sum('falsePass'),falseReject:sum('falseReject'),mismatches:sum('mismatch'),maxPointError:Math.max(...rows.map(q=>q.pointError)),maxForceError:Math.max(...rows.map(q=>q.forceError)),maxShareError:Math.max(...rows.map(q=>q.shareError)),maxPressureError:Math.max(...rows.map(q=>q.pressureError)),workProxy:cost,referenceWorkProxy:base,...Object.fromEntries(Object.keys(counts()).flatMap(k=>[[k,work('trialWork',k)],['reference'+k[0].toUpperCase()+k.slice(1),work('oracleWork',k)]])),rows};
}
module.exports={evaluate,run,fixture,prepare,physicalRange,pressureHull,project,verify,witness,contains,counts,reviewLowerNormal};
