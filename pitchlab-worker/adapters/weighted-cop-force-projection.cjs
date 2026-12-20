'use strict';
// Public artificial coplanar convex contact patches, exact prescribed
// normal shares and isotropic Coulomb disks, prescribed roll/pitch moment.
// No yaw/friction distribution/body dynamics or human measurement.
const EPS=1e-8,add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]),mul=(a,k)=>a.map(v=>v*k),dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),norm=a=>Math.hypot(...a),cross=(a,b)=>a[0]*b[1]-a[1]*b[0];
const vec=v=>Array.isArray(v)&&v.length===2&&v.every(Number.isFinite)&&norm(v)<1e6;
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
function hull(points){
 const s=points.slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]),q=s.filter((p,i)=>i===0||p[0]!==s[i-1][0]||p[1]!==s[i-1][1]);if(q.length<3)return q;
 const chain=ps=>{const r=[];for(const p of ps){while(r.length>=2&&cross(sub(r.at(-1),r.at(-2)),sub(p,r.at(-1)))<=0)r.pop();r.push(p);}return r;};
 return chain(q).slice(0,-1).concat(chain(q.slice().reverse()).slice(0,-1));
}
const patchValid=p=>Array.isArray(p)&&p.length>=3&&p.length<=16&&p.every(vec)&&hull(p).length>=3;
const flags=['fixedLoads','knownMoment','coplanar','isotropicFriction','knownPatches','sameReference','noCoupledYawConstraint'];
function prepare(f){
 if(!f||!flags.every(k=>f[k]===true)||!vec(f.p)||!vec(f.moment)||!vec(f.query)||!Number.isFinite(f.h)||f.h<.01||f.h>10||
  !Array.isArray(f.patches)||f.patches.length!==2||!f.patches.every(patchValid)||!Array.isArray(f.N)||f.N.length!==2||!Array.isArray(f.cap)||f.cap.length!==2||
  !Array.isArray(f.mu)||f.mu.length!==2||![...f.N,...f.cap,...f.mu].every(Number.isFinite)||f.cap.some(x=>x<0||x>1e6)||f.mu.some(x=>x<0||x>10))
  return {kind:'unknown',reason:'unknown-premise'};
 const loadTol=EPS*Math.max(1,...f.N.map(Math.abs),...f.cap);
 if(f.N.some((n,i)=>n < -loadTol||n>f.cap[i]+loadTol))return {kind:'empty',reason:'normal-load'};
 if(f.N.some((n,i)=>n<0||n>f.cap[i]))return {kind:'unknown',reason:'normal-boundary'};
 const N=f.N[0]+f.N[1];if(N<1e-7)return {kind:'unknown',reason:'zero-total-normal'};
 const w=f.N.map(x=>x/N),r=f.N.map((x,i)=>x*f.mu[i]),R=r[0]+r[1],origin=add(f.p,[-f.moment[1]/N,f.moment[0]/N]),scale=N/f.h;
 if(![N,R,scale,...origin].every(Number.isFinite)||scale>1e9)return {kind:'unknown',reason:'nonfinite-scale'};
 return {kind:'ok',N,w,r,R,origin,scale,patches:f.patches.map(hull)};
}
function pairHull(ctx){
 const points=[];for(const p of ctx.patches[0])for(const q of ctx.patches[1])points.push(add(mul(p,ctx.w[0]),mul(q,ctx.w[1])));
 return {poly:hull(points),pairs:points.length};
}
// Convex Minkowski sum by edge directions, not pair-vertex enumeration.
// Start at bottom-left vertex of each oriented hull. Merge scaled edge
// vectors in polar order, preserving the common support function.
function edgeMerge(ctx){
 let origin=[0,0],edges=[];
 for(let i=0;i<2;i++){
  const p=ctx.patches[i],w=ctx.w[i];if(w===0)continue;
  let j=0;for(let k=1;k<p.length;k++)if(p[k][1]<p[j][1]||(p[k][1]===p[j][1]&&p[k][0]<p[j][0]))j=k;
  origin=add(origin,mul(p[j],w));
  for(let k=0;k<p.length;k++){
   const v=mul(sub(p[(k+1)%p.length],p[k]),w),a=Math.atan2(v[1],v[0]);edges.push({v,a:a<0?a+2*Math.PI:a});
  }
 }
 edges.sort((a,b)=>a.a-b.a);
 const points=[origin];let q=origin;for(let i=0;i<edges.length-1;i++){q=add(q,edges[i].v);points.push(q);}
 return {poly:hull(points),edges:edges.length};
}
const toForce=(ctx,p)=>mul(sub(ctx.origin,p),ctx.scale);
const toCop=(ctx,f)=>sub(ctx.origin,mul(f,1/ctx.scale));
const forcePoly=(ctx,poly)=>hull(poly.map(p=>toForce(ctx,p)));
function polyMargin(poly,x){
 if(poly.length<3)return -Infinity;
 let m=Infinity;for(let i=0;i<poly.length;i++){
  const p=poly[i],q=poly[(i+1)%poly.length],d=sub(q,p),l=norm(d);if(l===0)continue;
  m=Math.min(m,cross(d,sub(x,p))/l);
 }return m;
}
function closestSegment(p,q,x,lo=0,hi=1){
 const d=sub(q,p),dd=dot(d,d);return dd>0?add(p,mul(d,clamp(dot(sub(x,p),d)/dd,lo,hi))):p.slice();
}
function closestPoly(poly,x){
 if(polyMargin(poly,x)>=0)return x.slice();
 let best=null,bestD=Infinity;for(let i=0;i<poly.length;i++){
  const p=closestSegment(poly[i],poly[(i+1)%poly.length],x),dist=norm(sub(p,x));if(dist<bestD){best=p;bestD=dist;}
 }return best;
}
const closestDisk=(x,R)=>norm(x)<=R?x.slice():mul(x,R/norm(x));
const tolFor=(ctx,poly,q)=>EPS*Math.max(1,ctx.R,norm(q),...poly.map(norm));
function desiredStatus(ctx,poly,query,tol){
 const m=Math.min(polyMargin(poly,query),ctx.R-norm(query));
 return m < -tol?'reject':m>tol?'pass':'unknown';
}
function setStatus(ctx,poly,tol){
 if(poly.length<3)return 'unknown';
 const near=closestPoly(poly,[0,0]),d=norm(near);
 if(d>ctx.R+tol)return 'empty';
 if(ctx.R===0&&polyMargin(poly,[0,0])>tol)return 'nonempty';
 if(Math.abs(d-ctx.R)<=tol)return 'unknown';
 return 'nonempty';
}
function unavailable(kind,reason,counts={}){
 return {set:kind==='empty'?'empty':'unknown',desired:kind==='empty'?'reject':'unknown',point:null,reason,pairs:0,edges:0,enumerated:0,...counts};
}
// Independent exact convex projection: enumerate nearest positions on
// every polygon-edge subsegment clipped to the friction disk plus the
// unconstrained disk projection. A true interior request is also a
// candidate. Any optimum on the circle but not an edge is the disk
// projection; the others lie on a clipped polygon edge.
function oracleProjection(ctx,poly,query,tol){
 const set=setStatus(ctx,poly,tol),desired=set==='empty'?'reject':set==='unknown'?'unknown':desiredStatus(ctx,poly,query,tol);
 if(set!=='nonempty')return {set,desired,point:null,enumerated:0};
 const points=[],accept=p=>polyMargin(poly,p)>=-tol*.1&&norm(p)<=ctx.R+tol*.1;
 if(accept(query))points.push(query.slice());
 const disk=closestDisk(query,ctx.R);if(accept(disk))points.push(disk);
 for(let i=0;i<poly.length;i++){
  const p=poly[i],q=poly[(i+1)%poly.length],d=sub(q,p),dd=dot(d,d);if(dd===0)continue;
  const t0=-dot(p,d)/dd,perp=add(p,mul(d,t0)),delta=(ctx.R*ctx.R-dot(perp,perp))/dd;
  if(delta<0)continue;
  const h=Math.sqrt(delta),lo=Math.max(0,t0-h),hi=Math.min(1,t0+h);
  if(lo<=hi){const x=closestSegment(p,q,query,lo,hi);if(accept(x))points.push(x);}
 }
 if(!points.length)return {set:'unknown',desired:'unknown',point:null,enumerated:poly.length+2};
 let best=points[0];for(const p of points.slice(1))if(norm(sub(p,query))<norm(sub(best,query)))best=p;
 return {set,desired,point:best,enumerated:poly.length+2};
}
function exactPrepared(ctx,query){
 const h=pairHull(ctx),poly=forcePoly(ctx,h.poly),tol=tolFor(ctx,poly,query);
 return {...oracleProjection(ctx,poly,query,tol),reason:'exact',pairs:h.pairs,edges:0};
}
function exact(f){
 const ctx=prepare(f);return ctx.kind==='ok'?exactPrepared(ctx,f.query):unavailable(ctx.kind,ctx.reason);
}
function pipeline(f,mode){
 if(mode===0)return {...exact(f),actualCalls:1};
 const ctx=prepare(f);
 if(ctx.kind!=='ok')return {...unavailable(ctx.kind,ctx.reason),actualCalls:1};
 const m=edgeMerge(ctx),poly=forcePoly(ctx,m.poly),tol=tolFor(ctx,poly,f.query);
 if(poly.length>=3&&(ctx.R===0||ctx.R>4*tol)){
  const desired=desiredStatus(ctx,poly,f.query,tol*4);
  if(desired==='pass')return {set:'nonempty',desired,point:f.query.slice(),reason:'identity',actualCalls:0,pairs:0,edges:m.edges,enumerated:0};
  if(mode===2&&desired==='reject'){
   const disk=closestDisk(f.query,ctx.R);
   if(polyMargin(poly,disk)>4*tol)return {set:'nonempty',desired,point:disk,reason:'disk-projection',actualCalls:0,pairs:0,edges:m.edges,enumerated:0};
   const pp=closestPoly(poly,f.query);
   if(norm(pp)<ctx.R-4*tol)return {set:'nonempty',desired,point:pp,reason:'polygon-projection',actualCalls:0,pairs:0,edges:m.edges,enumerated:0};
   const set=setStatus(ctx,poly,tol*4);
   if(set==='empty')return {set,desired:'reject',point:null,reason:'empty-intersection',actualCalls:0,pairs:0,edges:m.edges,enumerated:0};
  }
 }
 return {...exactPrepared(ctx,f.query),actualCalls:1,edges:m.edges};
}
// Independent constructive decomposition on the exact pair-vertex hull:
// choose one triangle of its fan, recover per-foot pressure point convex
// mixtures and distributed friction forces proportional to their caps.
function decomposition(f,projection){
 if(projection===null)return {ok:true,copResidual:0,forceResidual:0,momentResidual:0};
 const ctx=prepare(f);if(ctx.kind!=='ok')return {ok:false,copResidual:1e9,forceResidual:1e9,momentResidual:1e9};
 const pair=[];for(const p of ctx.patches[0])for(const q of ctx.patches[1])pair.push({p,q,s:add(mul(p,ctx.w[0]),mul(q,ctx.w[1]))});
 const h=hull(pair.map(x=>x.s)),target=toCop(ctx,projection),tol=EPS*Math.max(1,norm(target),...h.map(norm)),pick=s=>pair.reduce((a,b)=>norm(sub(a.s,s))<norm(sub(b.s,s))?a:b);
 let c1,c2,bestDen=0;
 for(let k=1;k+1<h.length;k++){
  const x=h[0],y=h[k],z=h[k+1],e=sub(y,x),g=sub(z,x),d=sub(target,x),den=cross(e,g);if(Math.abs(den)<1e-15||Math.abs(den)<=bestDen)continue;
  const b=cross(d,g)/den,c=cross(e,d)/den,a=1-b-c;if(Math.min(a,b,c)<-1e-7)continue;
  const v=[pick(x),pick(y),pick(z)],w=[a,b,c];
  c1=v.reduce((s,o,i)=>add(s,mul(o.p,w[i])),[0,0]);c2=v.reduce((s,o,i)=>add(s,mul(o.q,w[i])),[0,0]);bestDen=Math.abs(den);
 }
 if(!c1)return {ok:false,copResidual:1e9,forceResidual:1e9,momentResidual:1e9};
 const cop=add(mul(c1,ctx.w[0]),mul(c2,ctx.w[1])),copResidual=norm(sub(cop,target));
 const fs=ctx.R>0?ctx.r.map(r=>mul(projection,r/ctx.R)):[[0,0],[0,0]],sum=add(fs[0],fs[1]),forceResidual=norm(sub(sum,projection));
 const M=[ctx.N*(cop[1]-f.p[1])+f.h*sum[1],-ctx.N*(cop[0]-f.p[0])-f.h*sum[0]],momentResidual=norm(sub(M,f.moment)),ftol=EPS*Math.max(1,ctx.R,ctx.N,norm(projection),norm(f.moment));
 return {ok:copResidual<=tol*10&&polyMargin(ctx.patches[0],c1)>=-tol*10&&polyMargin(ctx.patches[1],c2)>=-tol*10&&forceResidual<=ftol*10&&momentResidual<=ftol*10&&fs.every((v,i)=>norm(v)<=ctx.r[i]+ftol),
  copResidual,forceResidual,momentResidual};
}
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
const rotated=(p,a)=>[p[0]*Math.cos(a)-p[1]*Math.sin(a),p[0]*Math.sin(a)+p[1]*Math.cos(a)];
function rectangle(c,hx,hy,a=0){return [[-hx,-hy],[hx,-hy],[hx,hy],[-hx,hy]].map(p=>add(c,rotated(p,a)));}
function ellipse(c,rx,ry,n,a){return Array.from({length:n},(_,i)=>add(c,rotated([rx*Math.cos(2*Math.PI*i/n),ry*Math.sin(2*Math.PI*i/n)],a)));}
function makeFixture(f,view){
 const r=random((f.seed+Math.imul(view+1,95273))>>>0),yaw=(r()-.5)*2*Math.PI,h=.55+.3*r(),total=450+420*r(),share=.25+.5*r(),d=.13+.06*r(),c1=[-d,.03],c2=[d,-.02],rx=.11+.04*r(),ry=.055+.025*r();
 let N=[total*share,total*(1-share)],mu=[.45,.55],moment=[(r()-.5)*15,(r()-.5)*15],unknownLoad=false,unknownMoment=false,cap=[total,total];
 let patches=[ellipse(c1,rx,ry,4+f.index%5,(r()-.5)*.5),ellipse(c2,rx*.9,ry*1.1,4+(f.index+2)%5,(r()-.5)*.5)],fc=[0,0],query=[0,0];
 if(view===1||view===5)mu=[.022,.028];
 if(view===2)mu=[.95,.92];
 if(view===3)mu=[.26,.28];
 if(view===4)mu=[.13,.16];
 if(view===6)N=[0,total];
 if(view===7)cap[0]=.7*N[0];
 if(view===8)unknownLoad=true;
 if(view===9)mu=[.28,.28];
 if(view===10)mu=[0,0];
 if(view===11)unknownMoment=true;
 if(view===12)mu=[.2,.7];
 if(view===13)N=[0,0];
 if(view===14)mu=[.3,.3];
 if(view===15)mu=[.9,.9];
 const R=N[0]*mu[0]+N[1]*mu[1];
 if(view===0){query=[.008*total,-.006*total];}
 if(view===1){query=[2.5*R,.2*R];}
 if(view===2){query=[.64*R,.1*R];}
 if(view===3){fc=[.83*R,0];query=[1.7*R,.75*R];}
 if(view===4){fc=[3.8*R,0];query=[0,0];}
 if(view===5){query=[R,0];}
 if(view===6){query=[.005*total,0];}
 if(view===9||view===15){
  const hx=.10,hy=.07;patches=[rectangle(c1,hx,hy),rectangle(c2,hx,hy)];
  if(view===9){fc=[R+total/h*hx,0];query=[0,.2*R];}
  else query=[total/h*hx,0];
 }
 if(view===10){query=[.15*total,0];}
 if(view===12){fc=[.8*R,.1*R];query=[1.1*R,-.6*R];}
 if(view===14){const hx=h/total*.35*R,hy=h/total*.35*R;patches=[rectangle(c1,hx,hy),rectangle(c2,hx,hy)];fc=[R,0];query=[1.5*R,.8*R];}
 const sum=N[0]+N[1],w=sum>0?N.map(x=>x/sum):[.5,.5],cp=add(mul(c1,w[0]),mul(c2,w[1])),origin=add(cp,mul(fc,h/Math.max(1,sum))),p=sub(origin,[-moment[1]/Math.max(1,sum),moment[0]/Math.max(1,sum)]);
 const translate=[(r()-.5)*2,(r()-.5)*2],world=q=>add(rotated(q,yaw),translate);
 return {patches:patches.map(poly=>poly.map(world)),N,cap,mu,h,p:world(p),moment:rotated(moment,yaw),query:rotated(query,yaw),fixedLoads:!unknownLoad,knownMoment:!unknownMoment,coplanar:true,isotropicFriction:true,knownPatches:true,sameReference:true,noCoupledYawConstraint:true};
}
function evaluate({mode},fixture){
 if(![0,1,2].includes(mode)||!Number.isSafeInteger(fixture.seed)||!Number.isInteger(fixture.index))return {ok:false,loss:1e9};
 const rows=Array.from({length:16},(_,view)=>{
  const f=makeFixture(fixture,view),ref=exact(f),trial=pipeline(f,mode),pointError=ref.point!==null&&trial.point!==null?norm(sub(ref.point,trial.point)):ref.point===trial.point?0:1e9;
  const ftol=EPS*Math.max(1,norm(f.query),...f.N.map(Math.abs)),w=decomposition(f,trial.point);
  const mismatch=Number(ref.set!==trial.set||ref.desired!==trial.desired||pointError>20*ftol||!w.ok);
  return {view,oracleSet:ref.set,oracleDesired:ref.desired,trialSet:trial.set,trialDesired:trial.desired,pointError,witness:w,reason:trial.reason,
   falseReject:Number(trial.desired==='reject'&&ref.desired!=='reject'),falsePass:Number(trial.desired==='pass'&&ref.desired!=='pass'),mismatch,
   actualCalls:trial.actualCalls,oraclePairs:ref.pairs,trialPairs:trial.pairs,cheapEdges:trial.edges,oracleCandidates:ref.enumerated,trialCandidates:trial.enumerated};
 });
 const sum=k=>rows.reduce((a,b)=>a+b[k],0),calls=sum('actualCalls');
 return {ok:sum('mismatch')===0,loss:calls/rows.length,views:rows.length,exactCalls:calls,savedCalls:rows.length-calls,pairVertices:sum('trialPairs'),referencePairs:sum('oraclePairs'),cheapEdges:sum('cheapEdges'),
  projectionBoundaryCandidates:sum('trialCandidates'),referenceBoundaryCandidates:sum('oracleCandidates'),falseReject:sum('falseReject'),falsePass:sum('falsePass'),mismatches:sum('mismatch'),maxPointError:Math.max(...rows.map(q=>q.pointError)),rows};
}
module.exports={evaluate,exact,pipeline,makeFixture,prepare,pairHull,edgeMerge,forcePoly,polyMargin,decomposition,closestPoly,closestDisk,toCop};
