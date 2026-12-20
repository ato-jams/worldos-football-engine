'use strict';
// Public artificial one-sample normal pressure and force region. No
// coupled per-foot traction/yaw, body/joint dynamics or human calibration.
const shares=require('./variable-load-cop-interval.cjs');
const {closestPoly,closestDisk,edgeMerge}=require('./weighted-cop-force-projection.cjs');
const EPS=1e-8,ATOL=1e-9,add=(a,b)=>[a[0]+b[0],a[1]+b[1]],sub=(a,b)=>[a[0]-b[0],a[1]-b[1]],mul=(a,k)=>[a[0]*k,a[1]*k],dot=(a,b)=>a[0]*b[0]+a[1]*b[1],norm=a=>Math.hypot(...a),clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const vec=v=>Array.isArray(v)&&v.length===2&&v.every(Number.isFinite)&&norm(v)<1e4;
const flags=['sameMomentReference','knownRollPitchMoment','knownComState','knownAccelerationOffset','trapezoidUpdate','constantWithinStepAcceleration','knownCaptureRate','commonIsotropicFriction','independentPressureShear','noYawConstraint','knownNextRegions'];
function shareInput(f,c){return {...f.load,patches:f.patches,cop:c};}
function prepare(f){
 if(!f||!flags.every(k=>f[k]===true)||![f.p,f.v,f.drag,f.moment,f.target].every(vec)||![f.h,f.mass,f.dt,f.omega,f.mu].every(Number.isFinite)||
 f.h<.01||f.h>10||f.mass<=0||f.mass>1e4||f.dt<.001||f.dt>1||f.omega<.1||f.omega>30||f.mu<0||f.mu>10||
 !Array.isArray(f.regions)||f.regions.length>16||!f.regions.every(r=>r&&['position','capture'].includes(r.kind)&&vec(r.normal)&&norm(r.normal)>1e-9&&vec(r.anchor)))
 return {kind:'unknown',reason:'unknown-premise'};
 if(!f.load||!Number.isFinite(f.load.total)||f.load.total<1e-7)return {kind:'unknown',reason:'unknown-load'};
 const N=f.load.total,origin=add(f.p,[-f.moment[1]/N,f.moment[0]/N]),sh=shares.prepare(shareInput(f,origin));
 if(sh.kind!=='ok')return sh;
 const k=N/(f.h*f.mass),baseP=add(add(f.p,mul(f.v,f.dt)),mul(f.drag,.5*f.dt*f.dt)),baseV=add(f.v,mul(f.drag,f.dt)),baseC=add(baseP,mul(baseV,1/f.omega)),pc=.5*k*f.dt*f.dt,cc=pc+k*f.dt/f.omega,R=f.h*f.mu,q=sub(f.target,origin);
 if(![k,pc,cc,R,...baseP,...baseC,...q].every(Number.isFinite)||pc<1e-9||cc<1e-9)return {kind:'unknown',reason:'uncertain-scale'};
 const planes=f.regions.map(r=>{const n=mul(r.normal,1/norm(r.normal)),coeff=r.kind==='position'?pc:cc,base=r.kind==='position'?baseP:baseC;return {n:mul(n,-1),b:dot(n,sub(r.anchor,base))/coeff};});
 if(planes.some(z=>!Number.isFinite(z.b)||Math.abs(z.b)>1e6))return {kind:'unknown',reason:'uncertain-planes'};
 const tol=EPS*Math.max(1,R,norm(q),...sh.p.flat().map(norm));
 return {kind:'ok',f,N,origin,sh,k,baseP,baseV,baseC,pc,cc,R,q,planes,tol};
}
function result(kind,reason,counts={},desired='unknown',point=null,range=null,selected=null,witness=null){
 return {kind,reason,desired,point,range,selected,witness,pairs:0,edges:0,triples:0,planeVisits:0,projectionCandidates:0,supportEvaluations:0,shareExactCalls:0,...counts};
}
function clip(poly,n,b){
 if(!poly.length)return [];
 const out=[];for(let i=0;i<poly.length;i++){
  const x=poly[i],y=poly[(i+1)%poly.length],dx=dot(n,x)-b,dy=dot(n,y)-b;
  if(dx<=0)out.push(x);
  if((dx<0&&dy>0)||(dx>0&&dy<0))out.push(add(x,mul(sub(y,x),dx/(dx-dy))));
 }
 return shares.hull(out);
}
function clipAll(poly,planes,slack){
 let visits=0;for(const {n,b} of planes){visits+=poly.length;poly=clip(poly,n,b+slack);if(!poly.length)break;}
 return {poly,visits};
}
function diskDistance(poly){
 if(!poly.length)return Infinity;
 if(poly.length===1)return norm(poly[0]);
 if(poly.length===2){const p=poly[0],d=sub(poly[1],p),dd=dot(d,d);return norm(dd>0?add(p,mul(d,clamp(-dot(p,d)/dd,0,1))):p);}
 return norm(closestPoly(poly,[0,0]));
}
const minPlaneMargin=(planes,x)=>Math.min(Infinity,...planes.map(z=>z.b-dot(z.n,x)));
function geometricStatus(ctx,U){
 if(U.length<3)return {kind:'unknown',visits:0};
 const e=clipAll(U,ctx.planes,4*ctx.tol),em=diskDistance(e.poly),base={visits:e.visits};
 if(em>ctx.R+4*ctx.tol)return {...base,kind:'empty'};
 const n=clipAll(U,ctx.planes,0),c=clipAll(U,ctx.planes,-4*ctx.tol);base.visits+=n.visits+c.visits;
 if(ctx.R===0&&shares.margin(U,[0,0])>4*ctx.tol&&minPlaneMargin(ctx.planes,[0,0])>4*ctx.tol)return {...base,kind:'nonempty',poly:n.poly};
 if(n.poly.length<3||c.poly.length<3||diskDistance(c.poly)>=ctx.R-4*ctx.tol)return {...base,kind:'unknown'};
 return {...base,kind:'nonempty',poly:n.poly};
}
function project(ctx,poly){
 const accept=x=>shares.margin(poly,x)>=-ctx.tol*.1&&norm(x)<=ctx.R+ctx.tol*.1;
 if(ctx.R===0)return {point:[0,0],candidates:1};
 const q=ctx.q,points=[];
 if(accept(q))points.push(q);
 const d=closestDisk(q,ctx.R);if(accept(d))points.push(d);
 for(let i=0;i<poly.length;i++){
  const p=poly[i],v=sub(poly[(i+1)%poly.length],p),vv=dot(v,v);if(vv===0)continue;
  const t=-dot(p,v)/vv,pp=add(p,mul(v,t)),delta=(ctx.R*ctx.R-dot(pp,pp))/vv;
  if(delta<0)continue;const s=Math.sqrt(delta),lo=Math.max(0,t-s),hi=Math.min(1,t+s);
  if(lo<=hi){const x=add(p,mul(v,clamp(dot(sub(q,p),v)/vv,lo,hi)));if(accept(x))points.push(x);}
 }
 const point=points.length?points.reduce((a,b)=>norm(sub(a,q))<=norm(sub(b,q))?a:b):null;return {point,candidates:poly.length+2};
}
// Independent lifted convex pressure-mixture extremes from previous public
// task, now also attempt constructive witnesses at projected boundaries.
// If the boundary is numerically unresolved, return unknown, not success.
function exactShare(ctx,x){
 const sh=shares.prepare(shareInput(ctx.f,add(ctx.origin,x)));
 if(sh.kind!=='ok')return {ok:false,triples:0};
 const lift=shares.liftInterval(sh);
 if(!lift.min||!lift.max)return {ok:false,triples:lift.triples};
 let lo=Math.max(sh.lo,lift.min.a),hi=Math.min(sh.hi,lift.max.a);
 if(lo>hi+ATOL)return {ok:false,triples:lift.triples};
 if(lo>hi)lo=hi=clamp((lo+hi)/2,sh.lo,sh.hi);
 const selected=clamp(sh.target,lo,hi),span=lift.max.a-lift.min.a,t=span>ATOL?clamp((selected-lift.min.a)/span,0,1):0;
 const sum=[[0,0],[0,0]],w=[0,0];
 for(const [r,k] of [[lift.min,1-t],[lift.max,t]])for(let i=0;i<r.idx.length;i++){const v=lift.vertices[r.idx[i]],m=r.w[i]*k;sum[v.k]=add(sum[v.k],mul(v.p,m));w[v.k]+=m;}
 const witness=sum.map((p,i)=>w[i]>1e-12?mul(p,1/w[i]):sh.p[i][0]);
 return {ok:shares.checkWitness(sh,selected,witness).ok,range:[lo,hi],selected,witness,triples:lift.triples};
}
// Verify directly from original moment/force, explicit next p,v/capture,
// and original share/patch witness. No use of converted halfplanes here.
function verify(ctx,x,alpha,witness){
 const f=ctx.f,c=add(ctx.origin,x),force=mul(sub(ctx.origin,c),ctx.N/f.h),acc=add(mul(force,1/f.mass),f.drag),
  v=add(f.v,mul(acc,f.dt)),p=add(add(f.p,mul(f.v,f.dt)),mul(acc,.5*f.dt*f.dt)),capture=add(p,mul(v,1/f.omega));
 const sh=shares.prepare(shareInput(f,c));if(sh.kind!=='ok')return {ok:false,pressure:1e9,load:1e9,patch:1e9,friction:1e9,region:1e9,moment:1e9};
 const w=shares.checkWitness(sh,alpha,witness),friction=Math.max(0,norm(force)-f.mu*ctx.N,...[alpha,1-alpha].map(a=>norm(mul(force,a))-f.mu*ctx.N*a)),
  region=Math.max(0,...f.regions.map(r=>dot(mul(r.normal,1/norm(r.normal)),sub(r.kind==='position'?p:capture,r.anchor)))),
  moment=norm(sub([ctx.N*(c[1]-f.p[1])+f.h*force[1],-ctx.N*(c[0]-f.p[0])-f.h*force[0]],f.moment));
 return {ok:w.ok&&friction<=ctx.tol*ctx.N/f.h*8&&region<=ctx.tol*Math.max(ctx.pc,ctx.cc)*8&&moment<=ctx.tol*ctx.N*8,
  pressure:w.residual,load:w.loadViolation,patch:w.patchViolation,friction,region,moment};
}
function exactPrepared(ctx){
 const h=shares.rangeHull(ctx.sh),g=geometricStatus(ctx,h.poly),counts={pairs:h.pairs,planeVisits:g.visits};
 if(g.kind!=='nonempty')return result(g.kind,g.kind==='empty'?'full-region-empty':'boundary-unknown',counts,g.kind==='empty'?'reject':'unknown');
 const proj=project(ctx,g.poly);counts.projectionCandidates=proj.candidates;
 if(!proj.point)return result('unknown','projection-unknown',counts);
 const w=exactShare(ctx,proj.point);counts.triples=w.triples;counts.shareExactCalls=1;
 if(!w.ok||!verify(ctx,proj.point,w.selected,w.witness).ok)return result('unknown','share-witness-unknown',counts);
 const m=Math.min(shares.margin(h.poly,ctx.q),minPlaneMargin(ctx.planes,ctx.q),ctx.R-norm(ctx.q)),desired=m>ctx.tol?'pass':m < -ctx.tol?'reject':'unknown';
 return result('nonempty','full-projection',counts,desired,proj.point,w.range,w.selected,w.witness);
}
function exact(f){const ctx=prepare(f);return ctx.kind==='ok'?exactPrepared(ctx):result(ctx.kind,ctx.reason,{},ctx.kind==='empty'?'reject':'unknown');}
// Cheap necessary disjointness. The support of the variable-share
// convex pressure region in a direction is max over the TWO allowed
// share endpoints of the weighted per-patch support.
// If any region halfplane is disjoint from this pressure region or the
// friction disk, or a direction separates the disk and pressure, no
// point can satisfy all. No general feasible admission from this.
function cheapDisjoint(ctx){
 let evals=0,ambiguous=false;
 const support=n=>{
  const h=ctx.sh.p.map(p=>Math.max(...p.map(x=>dot(n,x))));evals+=ctx.sh.p[0].length+ctx.sh.p[1].length;
  return Math.max(ctx.sh.lo*h[0]+(1-ctx.sh.lo)*h[1],ctx.sh.hi*h[0]+(1-ctx.sh.hi)*h[1]);
 };
 for(const {n,b} of ctx.planes){
  if(-ctx.R>b+4*ctx.tol)return {empty:true,evals};
  const lo=-support(mul(n,-1));if(lo>b+4*ctx.tol)return {empty:true,evals};
  if(Math.min(Math.abs(-ctx.R-b),Math.abs(lo-b))<=4*ctx.tol)ambiguous=true;
 }
 // Axis directions plus direction of the patch-combined center. No
 // claim of completeness; unknown/coupled rejection needs full region.
 const dirs=[[1,0],[-1,0],[0,1],[0,-1]];
 const c=ctx.sh.p.map(p=>mul(p.reduce(add,[0,0]),1/p.length)),a=(ctx.sh.lo+ctx.sh.hi)/2,center=add(mul(c[0],a),mul(c[1],1-a));
 if(norm(center)>ctx.tol)dirs.push(mul(center,-1/norm(center)));
 for(const n of dirs){const h=support(n);if(h< -ctx.R-4*ctx.tol)return {empty:true,evals};if(Math.abs(h+ctx.R)<=4*ctx.tol)ambiguous=true;}
 return {empty:false,evals,ambiguous};
}
// Independently rebuild both allowed endpoint slices using previously
// verified convex edge merge instead of pair enumeration. The full
// clipped/disk projection still runs; unknown geometry or ambiguous
// requested boundary falls back to the independent pair-hull reference.
function mergedProjection(ctx){
 const e0=edgeMerge({patches:ctx.sh.p,w:[ctx.sh.lo,1-ctx.sh.lo]}),e1=ctx.sh.lo===ctx.sh.hi?{poly:[],edges:0}:edgeMerge({patches:ctx.sh.p,w:[ctx.sh.hi,1-ctx.sh.hi]});
 const U=shares.hull(e0.poly.concat(e1.poly)),g=geometricStatus(ctx,U),counts={edges:e0.edges+e1.edges,planeVisits:g.visits};
 if(g.kind==='empty')return {ok:true,result:result('empty','merged-region-empty',counts,'reject')};
 if(g.kind!=='nonempty')return {ok:false,counts};
 const m=Math.min(shares.margin(U,ctx.q),minPlaneMargin(ctx.planes,ctx.q),ctx.R-norm(ctx.q));
 if(Math.abs(m)<=4*ctx.tol)return {ok:false,counts};
 const proj=project(ctx,g.poly);counts.projectionCandidates=proj.candidates;
 if(!proj.point)return {ok:false,counts};
 let w=null;
 if(shares.margin(U,proj.point)>4*ctx.tol){
  const s=shares.pipeline(shareInput(ctx.f,add(ctx.origin,proj.point)),2);
  counts.pairs=s.pairVertices;counts.triples=s.triples;counts.supportEvaluations=s.supportEvaluations;counts.shareExactCalls=s.actualCalls;
  if(s.kind==='feasible')w={ok:true,range:s.range,selected:s.selected,witness:s.witness};
 }
 if(!w){w=exactShare(ctx,proj.point);counts.triples=(counts.triples??0)+w.triples;counts.shareExactCalls=(counts.shareExactCalls??0)+1;}
 if(!w.ok||!verify(ctx,proj.point,w.selected,w.witness).ok)return {ok:false,counts};
 return {ok:true,result:result('nonempty','merged-projection',counts,m>0?'pass':'reject',proj.point,w.range,w.selected,w.witness)};
}
function pipeline(f,mode){
 if(mode===0)return {...exact(f),actualCalls:1};
 const ctx=prepare(f);if(ctx.kind!=='ok')return {...result(ctx.kind,ctx.reason,{},ctx.kind==='empty'?'reject':'unknown'),actualCalls:1};
 const d=cheapDisjoint(ctx);let counts={supportEvaluations:d.evals};
 if(d.empty)return {...result('empty','cheap-disjoint',counts,'reject'),actualCalls:0};
 if(mode>=2&&ctx.R-norm(ctx.q)>4*ctx.tol&&minPlaneMargin(ctx.planes,ctx.q)>4*ctx.tol){
  const s=shares.pipeline(shareInput(f,f.target),2);counts.pairs=s.pairVertices;counts.triples=s.triples;counts.supportEvaluations+=s.supportEvaluations;counts.shareExactCalls=s.actualCalls;
  if(s.kind==='feasible'&&s.actualCalls===0&&verify(ctx,ctx.q,s.selected,s.witness).ok)
   return {...result('nonempty','identity-share',counts,'pass',ctx.q,s.range,s.selected,s.witness),actualCalls:0};
 }
 if(mode===3&&!d.ambiguous&&Math.abs(ctx.R-norm(ctx.q))>4*ctx.tol&&ctx.planes.every(z=>Math.abs(z.b-dot(z.n,ctx.q))>4*ctx.tol)){
  const q=mergedProjection(ctx),r=q.ok?q.result:q.counts;
  for(const name of ['pairs','edges','triples','supportEvaluations','shareExactCalls','planeVisits','projectionCandidates'])r[name]=(r[name]??0)+(counts[name]??0);
  if(q.ok)return {...r,actualCalls:0};
  counts=r;
 }
 const r=exactPrepared(ctx);
 for(const name of ['pairs','edges','triples','supportEvaluations','shareExactCalls','planeVisits','projectionCandidates'])r[name]+=(counts[name]??0);
 return {...r,actualCalls:1};
}
function rand(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function rot(p,a){return [p[0]*Math.cos(a)-p[1]*Math.sin(a),p[0]*Math.sin(a)+p[1]*Math.cos(a)];}
const rect=(c,x,y)=>[[-x,-y],[x,-y],[x,y],[-x,y]].map(p=>add(p,c));
const ellipse=(c,rx,ry,k,b)=>Array.from({length:k},(_,i)=>add(c,rot([rx*Math.cos(2*Math.PI*i/k),ry*Math.sin(2*Math.PI*i/k)],b)));
function makeFixture(f,view){
 const r=rand((f.seed+Math.imul(view+1,71713))>>>0),h=.65+.18*r(),mass=55+30*r(),N=450+420*r(),dt=.12+.1*r(),omega=3+.7*r(),p=[.1,-.07],v=[.3+.4*r(),-.2+.4*r()],drag=[-.2+.4*r(),-.2+.4*r()],moment=[-5+10*r(),-5+10*r()],origin=add(p,[-moment[1]/N,moment[0]/N]),k=N/(h*mass),bp=add(add(p,mul(v,dt)),mul(drag,.5*dt*dt)),bv=add(v,mul(drag,dt)),bc=add(bp,mul(bv,1/omega)),pc=.5*k*dt*dt,cc=pc+k*dt/omega;
 const a=.15+.035*r(),b=.10+.03*r(),y=.075+.025*r(),c1=[-a,0],c2=[a,0];
 let patches=[ellipse(c1,b,y,4+f.index%5,.3*r()),ellipse(c2,b*.95,y*1.1,4+(f.index+2)%5,-.3*r())],q=[.012,-.008],R=.14,planes=[],opts={};
 let load={total:N,cap:[N,N],previous:.5,slew:2,dt,lower:0,upper:1,target:.4+.2*r(),fixedPatches:true,coplanar:true,knownCop:true,knownTotalNormal:true,knownPreviousLoad:true,knownSlew:true,knownCaps:true,sameReference:true};
 const plane=(kind,u,z)=>planes.push({kind,u,z});
 // Domain-plane normals u·(CoP-origin)<=z constructed from real-state
 // affine COM/capture inequalities, transformed back to world anchors.
 if(view===1){R=.035;q=[.17,.02];}
 if(view===2){R=.8;q=[.45,.1];}
 if(view===3){plane('position',[1,0],.035);q=[.13,0];}
 if(view===4){plane('capture',[0,1],.02);q=[0,.12];}
 if(view===5){R=.07;plane('position',[-1,0],-.045);q=[-.1,.2];}
 if(view===6)opts.commonIsotropicFriction=false;
 if(view===7)opts.knownCaptureRate=false;
 if(view===8){patches=patches.map(poly=>poly.map(x=>add(x,[.6,.55])));R=.09;}
 if(view===9){plane('position',[-1,0],-.6);}
 if(view===10){R=.08;plane('capture',[-1,0],-.13);}
 if(view===11){R=.07;plane('position',[-1,0],-R);}
 if(view===12){load.previous=.5;load.slew=0;}
 if(view===13){plane('capture',[1,0],q[0]);}
 if(view===14)load.knownPreviousLoad=false;
 if(view===15){R=.06;plane('position',[-1,0],-.045);plane('capture',[0,-1],-.045);}
 if(view===16){R=0;q=[.12,0];}
 if(view===17){load.cap=[.55*N,.55*N];load.target=.85;}
 if(view===18){patches=[rect(c1,b,y),rect(c2,b,y)];plane('position',[0,-1],-y);}
 if(view===19){plane('position',[1,0],q[0]+EPS*2);}
 const yaw=(r()-.5)*6,shift=[(r()-.5)*4,(r()-.5)*4],world=x=>add(rot(x,yaw),shift),regions=planes.map(({kind,u,z})=>{const n=mul(u,-1),base=kind==='position'?bp:bc,a=kind==='position'?pc:cc;return {kind,normal:rot(n,yaw),anchor:world(add(base,mul(n,a*z)))};});
 return {patches:patches.map(poly=>poly.map(x=>world(add(origin,x)))),p:world(p),v:rot(v,yaw),drag:rot(drag,yaw),moment:rot(moment,yaw),target:world(add(origin,q)),h,mass,dt,omega,mu:R/h,load,regions,...Object.fromEntries(flags.map(s=>[s,true])),...opts};
}
function evaluate({mode},fixture){
 if(![0,1,2,3].includes(mode)||!Number.isInteger(fixture.index)||!Number.isSafeInteger(fixture.seed))return {ok:false,loss:1e9};
 const rows=Array.from({length:20},(_,view)=>{
  const f=makeFixture(fixture,view),ctx=prepare(f),r=exact(f),z=pipeline(f,mode),both=r.point!==null&&z.point!==null,pointError=both?norm(sub(r.point,z.point)):r.point===z.point?0:1e9,
  rangeError=both?Math.max(...r.range.map((x,i)=>Math.abs(x-z.range[i]))):r.range===z.range?0:1e9,selectedError=both?Math.abs(r.selected-z.selected):r.selected===z.selected?0:1e9,
  w=both?verify(ctx,z.point,z.selected,z.witness):{ok:z.witness===null,pressure:0,load:0,patch:0,friction:0,region:0,moment:0};
  return {view,oracle:r.kind,trial:z.kind,oracleDesired:r.desired,trialDesired:z.desired,reason:z.reason,pointError,rangeError,selectedError,witness:w,
   mismatch:Number(r.kind!==z.kind||r.desired!==z.desired||pointError>EPS*20||rangeError>ATOL*20||selectedError>ATOL*20||!w.ok),
   falseReject:Number(z.kind==='empty'&&r.kind!=='empty'||z.desired==='reject'&&r.desired!=='reject'),falsePass:Number(z.kind==='nonempty'&&r.kind!=='nonempty'||z.desired==='pass'&&r.desired!=='pass'),
   actualCalls:z.actualCalls,pairs:z.pairs,edges:z.edges,referencePairs:r.pairs,triples:z.triples,referenceTriples:r.triples,planeVisits:z.planeVisits,projectionCandidates:z.projectionCandidates,supportEvaluations:z.supportEvaluations,shareExactCalls:z.shareExactCalls};
 });
 const sum=k=>rows.reduce((s,r)=>s+r[k],0);
 return {ok:sum('mismatch')===0,loss:sum('actualCalls')/rows.length,views:rows.length,exactCalls:sum('actualCalls'),pairs:sum('pairs'),edges:sum('edges'),referencePairs:sum('referencePairs'),triples:sum('triples'),referenceTriples:sum('referenceTriples'),planeVisits:sum('planeVisits'),projectionCandidates:sum('projectionCandidates'),supportEvaluations:sum('supportEvaluations'),shareExactCalls:sum('shareExactCalls'),falseReject:sum('falseReject'),falsePass:sum('falsePass'),mismatches:sum('mismatch'),maxPointError:Math.max(...rows.map(r=>r.pointError)),maxRangeError:Math.max(...rows.map(r=>r.rangeError)),maxSelectedError:Math.max(...rows.map(r=>r.selectedError)),rows};
}
module.exports={evaluate,exact,pipeline,makeFixture,prepare,verify,clipAll,exactShare,cheapDisjoint,geometricStatus,project};
