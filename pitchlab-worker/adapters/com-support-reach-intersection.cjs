'use strict';
// Public artificial horizontal COM proxy and two fixed terminal hip offsets.
// Necessary intersection of disks; no anatomical or engine force model.
const EPS=1e-8, add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),norm=a=>Math.hypot(...a);
const vec=(v,n)=>Array.isArray(v)&&v.length===n&&v.every(Number.isFinite)&&norm(v)<1e4;
const finite=(...v)=>v.every(Number.isFinite);
function valid(f){
 return f&&Number.isInteger(f.n)&&f.n>=2&&f.n<=4096&&
 finite(f.dt,f.A,f.height,f.Ls,f.Lc,f.mass,f.mu,f.maxNormal)&&f.dt>=1e-4&&f.dt<=.1&&f.A>=0&&f.A<1e4&&
 f.Ls>0&&f.Lc>0&&f.Ls<100&&f.Lc<100&&f.mass>0&&f.mu>=0&&f.maxNormal>0&&
 vec(f.p,2)&&vec(f.v,2)&&vec(f.support,3)&&vec(f.contact,3)&&vec(f.os,3)&&vec(f.oc,3);
}
function premises(f){return ['actualState','fixedClock','fixedHorizon','fixedSupport','fixedAnkleTarget','fixedHeight','fixedHipOffsets','sameProxy','semiImplicit','capKnown'].every(k=>f[k]===true);}
function centers(f){
 return [add(f.p,mul(f.v,f.n*f.dt)),sub(f.support.slice(0,2),f.os.slice(0,2)),sub(f.contact.slice(0,2),f.oc.slice(0,2))];
}
function tolerance(f){
 return EPS*Math.max(1,Math.abs(f.height),f.Ls,f.Lc,norm(f.p),norm(f.support),norm(f.contact),f.A*f.dt*f.dt*f.n*(f.n+1)/2);
}
function disks(f,pad=0){
 const c=centers(f),zs=f.height+f.os[2]-f.support[2],zc=f.height+f.oc[2]-f.contact[2],ls=f.Ls+pad,lc=f.Lc+pad;
 if(Math.abs(zs)>ls||Math.abs(zc)>lc)return null;
 return [{c:c[0],r:f.A*f.dt*f.dt*f.n*(f.n+1)/2+pad},{c:c[1],r:Math.sqrt(Math.max(0,ls*ls-zs*zs))+pad},{c:c[2],r:Math.sqrt(Math.max(0,lc*lc-zc*zc))+pad}];
}
// Translation-invariant positive lower bound of weighted squared-distance
// residual for all x. Every weight vector is nonnegative and sums to one.
function weightedResidual(ds,w){
 let r=0;for(let i=0;i<3;i++){r-=w[i]*ds[i].r*ds[i].r;for(let j=i+1;j<3;j++)r+=w[i]*w[j]*norm(sub(ds[i].c,ds[j].c))**2;}return r;
}
const weights=[[1/3,1/3,1/3],...[0,1,2].flatMap(i=>[[.5,.25,.25],[2/3,1/6,1/6],[.2,.4,.4]].map(w=>{let a=w.slice();[a[0],a[i]]=[a[i],a[0]];return a;}))];
function certify(f,mode){
 if(![1,2].includes(mode)||!valid(f))return {kind:'exact',reason:'not-screened',weightedChecks:0};
 if(!premises(f))return {kind:'exact',reason:'unknown-premise',weightedChecks:0};
 const tol=tolerance(f),ds=disks(f,8*tol); // conservative expanded geometry
 if(!ds)return {kind:'reject',reason:'vertical-reach',weightedChecks:0};
 for(let i=0;i<3;i++)for(let j=i+1;j<3;j++)if(norm(sub(ds[i].c,ds[j].c))>ds[i].r+ds[j].r+tol)return {kind:'reject',reason:'pair-disjoint',weightedChecks:0,pair:[i,j]};
 if(mode===1)return {kind:'exact',reason:'inconclusive',weightedChecks:0};
 let count=0;const margin=tol*(1+ds.reduce((a,d)=>a+d.r,0)+norm(sub(ds[0].c,ds[1].c))+norm(sub(ds[1].c,ds[2].c)));
 for(const w of weights){count++;if(weightedResidual(ds,w)>margin)return {kind:'reject',reason:'triple-weighted-disjoint',weightedChecks:count,weights:w};}
 return {kind:'exact',reason:'inconclusive',weightedChecks:count};
}
// Independent circle-boundary intersection construction. Does not call
// weighted residual or the preflight. Candidate centers and every isolated
// pair boundary crossing suffice for nonempty compact disk intersection.
function circleCandidates(ds){
 let points=ds.map(d=>d.c);
 for(let i=0;i<3;i++)for(let j=i+1;j<3;j++){
  const a=ds[i],b=ds[j],v=sub(b.c,a.c),d=norm(v);
  if(d<1e-15||d>a.r+b.r||d<Math.abs(a.r-b.r))continue;
  const u=mul(v,1/d),s=(a.r*a.r-b.r*b.r+d*d)/(2*d),q=Math.sqrt(Math.max(0,a.r*a.r-s*s)),base=add(a.c,mul(u,s)),perp=[-u[1],u[0]];
  points.push(add(base,mul(perp,q)),sub(base,mul(perp,q)));
 }
 // Candidate centers/intersections may sit on boundaries; a convex average
 // may supply an interior point when the intersection has interior.
 const inside=points.filter(p=>ds.every(d=>norm(sub(p,d.c))<=d.r+1e-12));
 if(inside.length)points.push(mul(inside.reduce(add,[0,0]),1/inside.length));
 return points;
}
function bestPoint(ds){
 let best=null;const pts=circleCandidates(ds);
 for(const p of pts){const margin=Math.min(...ds.map(d=>d.r-norm(sub(p,d.c))));if(!best||margin>best.margin)best={p,margin};}
 return best;
}
function geometryOracle(f){
 if(!valid(f))return {kind:'unknown',point:null};
 const tol=tolerance(f),raw=disks(f),wide=disks(f,2*tol);
 if(!wide)return {kind:'empty',point:null};
 if(!raw)return {kind:'unknown',point:null};
 const best=bestPoint(raw),expanded=bestPoint(wide);
 if(best.margin>tol)return {kind:'possible',point:best.p};
 if(expanded.margin>=-tol)return {kind:'unknown',point:null};
 return {kind:'empty',point:null};
}
// Exact artificial candidate: after independent set geometry, choose a
// point and independently integrate the constant acceleration needed to
// reach it. Every stance/acceleration/friction/load guard is still checked.
// Only this synthetic candidate is checked, not all paths.
function exact(f){
 if(!valid(f))return {kind:'unknown',geometry:'unknown',samples:0,guard:'invalid'};
 const g=geometryOracle(f);
 if(g.kind==='empty')return {kind:'reject',geometry:g.kind,samples:0,guard:'geometry'};
 if(g.kind==='unknown')return {kind:'unknown',geometry:g.kind,samples:0,guard:'geometry-boundary'};
 const tol=tolerance(f),c=add(f.p,mul(f.v,f.n*f.dt)),K=f.dt*f.dt*f.n*(f.n+1)/2,acc=mul(sub(g.point,c),1/K),N=f.mass*9.81;
 let p=f.p,v=f.v,reach=0,peakA=0,horizontalForce=0;
 for(let k=0;k<=f.n;k++){
  if(k>0){const old=v;v=add(v,mul(acc,f.dt));p=add(p,mul(v,f.dt));const realized=norm(mul(sub(v,old),1/f.dt));peakA=Math.max(peakA,realized);horizontalForce=Math.max(horizontalForce,f.mass*realized);}
  const hip=[p[0]+f.os[0],p[1]+f.os[1],f.height+f.os[2]];
  reach=Math.max(reach,norm(sub(hip,f.support)));
 }
 const endContact=norm(sub([p[0]+f.oc[0],p[1]+f.oc[1],f.height+f.oc[2]],f.contact));
 const guards=[['acceleration',peakA-f.A],['support-reach',reach-f.Ls],['contact-reach',endContact-f.Lc],['friction',(horizontalForce-f.mu*N)/f.mass],['load',(N-f.maxNormal)/f.mass]];
 const worst=guards.reduce((a,b)=>a[1]>=b[1]?a:b),kind=worst[1]>tol?'reject':worst[1]>=-tol?'unknown':'pass';
 return {kind,geometry:g.kind,samples:f.n,guard:worst[0],peakA,reach,endContact,horizontalForce,normal:N};
}
function pipeline(f,mode){
 const cert=certify(f,mode);
 if(cert.kind==='reject')return {kind:'reject',actualCalls:0,samples:0,cert};
 return {...exact(f),actualCalls:1,cert};
}
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function makeFixture(f,view){
 const r=random((f.seed+Math.imul(view+1,72391))>>>0),angle=(r()-.5)*2*Math.PI,cs=Math.cos(angle),sn=Math.sin(angle),rot=([x,y])=>[cs*x-sn*y,sn*x+cs*y],origin=[2*(r()-.5),2*(r()-.5)],world=p=>add(origin,rot(p)),s=.12+.13*r();
 const n=24+Math.floor(r()*90),dt=[1/120,1/240,1/480][f.index%3],K=dt*dt*n*(n+1)/2,height=.68+.19*r();
 let disksLocal=[[.1*s,0],[-.1*s,0],[.25*s,0]],radii=[s,s,s],pLocal=[0,0],mu=1,maxNormal=1200,mass=55+20*r(),vertical=false,unknown=false;
 if(view===1){disksLocal=[[0,0],[0,0],[3*s,0]];}
 if(view===2){disksLocal=[[1.2*s,0],[0,0],[2.4*s,0]];radii=[2*s,s,s];}
 if(view===3){disksLocal=[[2.4*s,0],[0,0],[1.2*s,0]];radii=[s,s,2*s];}
 if(view===4){
  const edge=1.85*s;disksLocal=[[edge/2,Math.sqrt(3)*edge/2],[0,0],[edge,0]];
 }
 if(view===10){disksLocal=[[0,2.26*s],[-.99*s,0],[.99*s,0]];radii=[2*s,s,s];}
 if(view===5){disksLocal=[[0,0],[0,0],[2*s+(f.index%3===0?0:f.index%3===1?1e-12:-1e-12),0]];}
 if(view===6){vertical=true;}
 if(view===7){unknown=true;disksLocal=[[0,0],[0,0],[3*s,0]];}
 if(view===8){disksLocal=[[0,0],[0,0],[1.45*s,0]];mu=0.0001;}
 if(view===9){maxNormal=mass*9.81*.6;}
 if(view===11){pLocal=[-2*s,0];}
 if(view===12){radii=[0,s,s];disksLocal=[[0,0],[0,0],[0,0]];}
 if(view===13){disksLocal=[[1.1*s,0],[0,0],[-1.2*s,0]];radii=[.6*s,1.1*s,s];}
 const p=world(pLocal),C=disksLocal.map(world),v=mul(sub(C[0],p),1/(n*dt)),A=radii[0]/K,os0=rot([-.05,0]),oc0=rot([.05,0]),os=[...os0,.015],oc=[...oc0,-.015];
 const support=[...add(C[1],os0),.05],contact=[...add(C[2],oc0),vertical?height+1.5:.08];
 const Ls=Math.hypot(radii[1],height+os[2]-support[2]),Lc=vertical?.5:Math.hypot(radii[2],height+oc[2]-contact[2]);
 return {p,v,n,dt,A,height,os,oc,support,contact,Ls,Lc,mass,mu,maxNormal,actualState:true,fixedClock:true,fixedHorizon:true,fixedSupport:true,fixedAnkleTarget:true,fixedHeight:true,fixedHipOffsets:!unknown,sameProxy:true,semiImplicit:true,capKnown:true};
}
function evaluate({mode},fixture){
 if(![0,1,2].includes(mode)||!Number.isSafeInteger(fixture.seed)||!Number.isInteger(fixture.index))return {ok:false,loss:1e9};
 const rows=Array.from({length:14},(_,view)=>{
  const f=makeFixture(fixture,view),ref=exact(f),trial=pipeline(f,mode),cert=trial.cert;
  return {view,oracle:ref.kind,geometry:ref.geometry,guard:ref.guard,trial:trial.kind,oracleSamples:ref.samples,trialSamples:trial.samples,actualCalls:trial.actualCalls,cert,
   falseReject:Number(trial.kind==='reject'&&ref.kind!=='reject'),falsePass:Number(trial.kind==='pass'&&ref.kind!=='pass'),mismatch:Number(trial.kind!==ref.kind),
   contradictedGeometry:Number(cert.kind==='reject'&&ref.geometry!=='empty')};
 });
 const sum=k=>rows.reduce((a,b)=>a+b[k],0),calls=sum('actualCalls');
 return {ok:sum('mismatch')===0&&sum('contradictedGeometry')===0,loss:calls/rows.length,views:rows.length,exactCalls:calls,savedCalls:rows.length-calls,exactSamples:sum('trialSamples'),referenceSamples:sum('oracleSamples'),
  falseReject:sum('falseReject'),falsePass:sum('falsePass'),mismatches:sum('mismatch'),contradictedGeometry:sum('contradictedGeometry'),rows};
}
module.exports={evaluate,exact,certify,pipeline,makeFixture,geometryOracle,weightedResidual,disks};
