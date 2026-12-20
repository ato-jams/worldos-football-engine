'use strict';
// Artificial continuous swept geometry for a no-new-contact path.
// A valid certified inner/outer shape and uniform per-segment error bound
// are premises, not inferred human or physical feasibility.
const EPS=2e-7, TIME=1e-9, AXIS=1e-6;
const add=(a,b)=>a.map((x,i)=>x+b[i]), sub=(a,b)=>a.map((x,i)=>x-b[i]), mul=(a,s)=>a.map(x=>x*s);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0), norm=a=>Math.hypot(...a), lerp=(a,b,t)=>add(a,mul(sub(b,a),t));
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]], basis=[[1,0,0],[0,1,0],[0,0,1]];
const vec=a=>Array.isArray(a)&&a.length===3&&a.every(x=>Number.isFinite(x)&&Math.abs(x)<=100);
const finite=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const work=()=>({dot:0,axes:0,intervals:0,quadratics:0,distanceTests:0,floorTests:0,ballPairs:0,footPairs:0,segments:0,boundAxes:0,witnessChecks:0,quickClear:0,quickReject:0,earlyStops:0});
const D=(a,b,w)=>{w.dot++;return dot(a,b);};
function preparePiece(p){
 if(!p||!vec(p.p0)||!vec(p.p1)||!vec(p.outer)||!p.outer.every(x=>x>=1e-4&&x<=2)||!(p.inner===null||vec(p.inner)&&p.inner.every((x,i)=>x>=1e-4&&x<=p.outer[i]))||
 !Array.isArray(p.axes)||p.axes.length!==3||!p.axes.every(vec)||!p.axes.every((a,i)=>Math.abs(norm(a)-1)<1e-11&&p.axes.every((b,j)=>i===j||Math.abs(dot(a,b))<1e-11))||
 Math.abs(Math.abs(dot(cross(p.axes[0],p.axes[1]),p.axes[2]))-1)>1e-10||
 !finite(p.centerError,0,2)||!finite(p.angleError,0,Math.PI))return null;
 // Every point with local norm <= outer radius moves at most this much.
 const delta=p.centerError+2*norm(p.outer)*Math.sin(p.angleError/2);
 return {...p,delta,sameInner:!!p.inner&&p.inner.every((x,i)=>x===p.outer[i])};
}
function prepare(f){
 if(!f||![f.knownSimultaneousCoverage,f.certifiedShapeBounds,f.certifiedMotionBounds,f.noNewBallContact].every(v=>v===true)||!vec(f.groundPoint)||!vec(f.groundNormal)||Math.abs(norm(f.groundNormal)-1)>1e-11||!finite(f.floorBand,0,.5)||!Array.isArray(f.segments)||f.segments.length<1||f.segments.length>12)return null;
 const segs=[];let t=0;
 for(const s of f.segments){
  if(!s||!finite(s.dt,.001,10)||!Array.isArray(s.feet)||s.feet.length!==2||!s.feet.every(a=>Array.isArray(a)&&a.length>=1&&a.length<=4)||!s.ball||!vec(s.ball.p0)||!vec(s.ball.p1)||!finite(s.ball.radius,.001,2)||!finite(s.ball.error,0,2))return null;
  const feet=s.feet.map(a=>a.map(preparePiece));if(feet.flat().some(x=>x===null))return null;
  if(segs.length){
   const prev=segs[segs.length-1],same=(a,b)=>a===null?b===null:!!b&&a.every((x,i)=>x===b[i]);
   if(prev.ball.radius!==s.ball.radius||norm(sub(prev.ball.p1,s.ball.p0))>EPS||prev.feet.some((a,i)=>a.length!==feet[i].length))return null;
   for(let side=0;side<2;side++)for(let j=0;j<feet[side].length;j++){
    const a=prev.feet[side][j],b=feet[side][j];
    // The nominal centre polylines must join; orientation envelopes may
    // differ provided they can overlap at the shared instant.
    if(norm(sub(a.p1,b.p0))>EPS||!same(a.outer,b.outer)||!same(a.inner,b.inner))return null;
    if(dot(cross(a.axes[0],a.axes[1]),a.axes[2])*dot(cross(b.axes[0],b.axes[1]),b.axes[2])<0)return null;
    const angle=Math.acos(Math.max(-1,Math.min(1,(a.axes.reduce((sum,v,i)=>sum+dot(v,b.axes[i]),0)-1)/2)));
    if(angle>a.angleError+b.angleError+EPS)return null;
   }
  }
  segs.push({...s,feet,t});t+=s.dt;
 }
 return {...f,segments:segs};
}
const radius=(a,h,axes,w)=>axes.reduce((s,v,i)=>s+Math.abs(D(a,v,w))*h[i],0);
function floor(p,f,w){
 w.floorTests++;
 const n=f.groundNormal,z0=D(sub(p.p0,f.groundPoint),n,w),z1=D(sub(p.p1,f.groundPoint),n,w);
 const at=z0<=z1?0:1,z=Math.min(z0,z1);
 const lo=z-radius(n,p.outer,p.axes,w)-p.delta;
 const hi=p.inner?z-radius(n,p.inner,p.axes,w)+p.delta:Infinity;
 if(hi< -f.floorBand-EPS)return {kind:'reject',at};
 if(lo> -f.floorBand+EPS)return {kind:'clear'};
 return {kind:'unknown'};
}
function localSegment(p,s,w){
 const x0=sub(s.p0,p.p0),x1=sub(s.p1,p.p1);
 return [p.axes.map(a=>D(x0,a,w)),p.axes.map(a=>D(x1,a,w))];
}
function d2At(q,h,t,w){
 w.distanceTests++;const x=lerp(q[0],q[1],t);
 return x.reduce((s,v,i)=>s+Math.max(0,Math.abs(v)-h[i])**2,0);
}
// Exact minimum distance squared between a linear point path and an
// axis-aligned solid. Six face crossings divide [0,1] into active sets;
// on each subinterval squared distance is a scalar quadratic.
function segmentBox(q,h,w){
 const x=q[0],v=sub(q[1],x),ts=[0,1];
 for(let i=0;i<3;i++)if(v[i]!==0)for(const b of [-h[i],h[i]]){
  const t=(b-x[i])/v[i];if(t>0&&t<1)ts.push(t);
 }
 ts.sort((a,b)=>a-b);
 let best=Infinity,at=0;
 const tryAt=t=>{const d2=d2At(q,h,t,w);if(d2<best){best=d2;at=t;}};
 tryAt(0);tryAt(1);
 for(let k=1;k<ts.length;k++){
  const l=ts[k-1],r=ts[k];if(l===r)continue;
  let A=0,B=0;const m=(l+r)/2;w.quadratics++;
  for(let i=0;i<3;i++){
   const z=x[i]+m*v[i],b=z< -h[i]?-h[i]:z>h[i]?h[i]:null;
   if(b!==null){A+=v[i]*v[i];B+=v[i]*(x[i]-b);}
  }
  tryAt(A?Math.max(l,Math.min(r,-B/A)):m);
 }
 return {d:Math.sqrt(best),at};
}
function lowerBox(q,h,w){
 // Relax the common time constraint to independent coordinate intervals.
 // The resulting distance is a lower bound, never an overlap proof.
 let d=0;for(let i=0;i<3;i++){w.boundAxes++;
  const l=Math.min(q[0][i],q[1][i]),r=Math.max(q[0][i],q[1][i]);d+=Math.max(0,l-h[i],-h[i]-r)**2;
 }return Math.sqrt(d);
}
function ball(p,s,w,quick=false){
 w.ballPairs++;const q=localSegment(p,s,w),err=p.delta+s.error;
 if(quick){
  if(lowerBox(q,p.outer,w)>s.radius+err+2*EPS){w.quickClear++;return {kind:'clear'};}
  if(p.inner)for(const at of [0,1,.5])if(Math.sqrt(d2At(q,p.inner,at,w))<s.radius-err-2*EPS){w.quickReject++;return {kind:'reject',at};}
 }
 const out=segmentBox(q,p.outer,w);
 if(out.d-err>s.radius+EPS)return {kind:'clear'};
 const inner=p.inner?(p.sameInner?out:segmentBox(q,p.inner,w)):null;
 if(inner&&inner.d+err<s.radius-EPS)return {kind:'reject',at:inner.at};
 return {kind:'unknown'};
}
function axesFor(a,b,w){
 const list=[...a.axes,...b.axes];let uncertain=false;
 for(const u of a.axes)for(const v of b.axes){const n=cross(u,v),d=norm(n);w.axes++;
  if(d===0){if(!u.every((x,i)=>x===v[i])&&!u.every((x,i)=>x===-v[i]))uncertain=true;continue;}
  if(d<AXIS){uncertain=true;continue;}
  list.push(mul(n,1/d));
 }
 return {list,uncertain};
}
// Time interval with |linear scalar(t)| <= R. Only divide for bracketed
// crossings; this avoids small-velocity cancellation outside [0,1].
function clip(q0,q1,R,w){
 w.intervals++;
 if(R<0)return null;
 if(q0>R&&q1>R||q0< -R&&q1< -R)return null;
 let lo=0,hi=1;const v=q1-q0;
 if(q0>R)lo=(R-q0)/v;
 else if(q0< -R)lo=(-R-q0)/v;
 if(q1>R)hi=(R-q0)/v;
 else if(q1< -R)hi=(-R-q0)/v;
 return [lo,hi];
}
function satSweep(a,b,w,early=false){
 w.footPairs++;
 const oa=a.outer.map(x=>x+a.delta),ob=b.outer.map(x=>x+b.delta);
 const ia=a.inner?.map(x=>x-a.delta),ib=b.inner?.map(x=>x-b.delta);
 const canInner=!!(ia&&ib&&ia.every(x=>x>EPS)&&ib.every(x=>x>EPS));
 const x0=sub(b.p0,a.p0),x1=sub(b.p1,a.p1);
 // A short separating time interval prefix is sufficient; no shortcut
 // uses a different set of SAT axes or converts unknown into clear.
 const prefix=[...a.axes,...b.axes];let outerLo=0,outerHi=1,outerEmpty=false;
 let innerLo=0,innerHi=1,innerEmpty=!canInner;const innerChecks=[];
 const visit=n=>{
  w.axes++;
  const q0=D(x0,n,w),q1=D(x1,n,w),R=radius(n,oa,a.axes,w)+radius(n,ob,b.axes,w);
  const q=clip(q0,q1,R+EPS,w);if(!q)outerEmpty=true;
  else{outerLo=Math.max(outerLo,q[0]);outerHi=Math.min(outerHi,q[1]);if(outerLo>outerHi+TIME)outerEmpty=true;}
  if(canInner){
   const Ri=radius(n,ia,a.axes,w)+radius(n,ib,b.axes,w);
   const v=clip(q0,q1,Ri-EPS,w);innerChecks.push([q0,q1,Ri]);
   if(!v)innerEmpty=true;
   else{innerLo=Math.max(innerLo,v[0]);innerHi=Math.min(innerHi,v[1]);if(innerLo>innerHi)innerEmpty=true;}
  }
 };
 if(early){
  for(const n of prefix){visit(n);if(outerEmpty){w.quickClear++;return {kind:'clear'};}}
  // Avoid constructing normalised edge axes if the first six already
  // prove disjoint time intervals.
  const es=axesFor(a,b,w);
  for(const n of es.list.slice(6)){visit(n);if(outerEmpty){w.quickClear++;return {kind:'clear'};}}
  if(!innerEmpty&&!es.uncertain){const at=(innerLo+innerHi)/2;if(innerChecks.every(([q0,q1,R])=>{w.witnessChecks++;return Math.abs(q0+(q1-q0)*at)<R-EPS/2;}))return {kind:'reject',at};}
  return {kind:'unknown'};
 }
 const es=axesFor(a,b,w);
 for(const n of es.list)visit(n);
 if(outerEmpty)return {kind:'clear'};
 if(!innerEmpty&&!es.uncertain){const at=(innerLo+innerHi)/2;if(innerChecks.every(([q0,q1,R])=>{w.witnessChecks++;return Math.abs(q0+(q1-q0)*at)<R-EPS/2;}))return {kind:'reject',at};}
 return {kind:'unknown'};
}
function check(f,mode=0){
 const w=work(),c=prepare(f);
 if(!c||![0,1,2,3,4].includes(mode))return {kind:'unknown',reason:'unknown-premise',segment:null,witness:null,work:w};
 const exit=mode===1||mode===3||mode===4, quickBall=mode===2||mode===4, quickSAT=mode===3||mode===4;
 let missing=null,rejection=null;
 const observe=(r,reason,j,s)=>{if(r.kind==='reject'&&!rejection)rejection={kind:'reject',reason,segment:j,witness:r.at,physicalTime:s.t+s.dt*r.at};if(r.kind==='unknown'&&!missing)missing={kind:'unknown',reason,segment:j,witness:null};return exit&&!!rejection;};
 for(let j=0;j<c.segments.length;j++){
  const s=c.segments[j];w.segments++;
  // Fixed order and pair order determine the canonical first rejection,
  // not the choice of optimization. Witness times may differ and are
  // independently valid strict violations, not impact predictions.
  for(const p of s.feet.flat())if(observe(floor(p,c,w),'floor',j,s)){w.earlyStops++;return {...rejection,work:w};}
  for(const p of s.feet.flat())if(observe(ball(p,s.ball,w,quickBall),'ball',j,s)){w.earlyStops++;return {...rejection,work:w};}
  for(const a of s.feet[0])for(const b of s.feet[1])if(observe(satSweep(a,b,w,quickSAT),'inter-foot',j,s)){w.earlyStops++;return {...rejection,work:w};}
 }
 return {...(rejection??missing??{kind:'clear',reason:'path-geometry-only',segment:null,witness:null}),work:w};
}
const rng=seed=>()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};
function rotation(yaw=0,pitch=0,roll=0){
 const c=Math.cos(yaw),s=Math.sin(yaw),p=Math.cos(pitch),q=Math.sin(pitch),u=Math.cos(roll),v=Math.sin(roll);
 return [[c*p,s*p,-q],[-s*u+c*q*v,c*u+s*q*v,p*v],[s*v+c*q*u,-c*v+s*q*u,p*u]];
}
const apply=(R,v)=>R.reduce((s,a,i)=>add(s,mul(a,v[i])),[0,0,0]);
function piece(p0,p1,outer,axes=basis,centerError=0,angleError=0,inner=outer){
 return {p0:p0.slice(),p1:p1.slice(),outer:outer.slice(),inner:inner?.slice()??null,axes:axes.map(a=>a.slice()),centerError,angleError};
}
function fixture(rec,view){
 const r=rng((rec.seed+Math.imul(view+1,17749))>>>0),hold=rec.family===1,count=hold?5:3;
 const h=[.12+.05*r(),.045+.025*r(),.035+.025*r()],k=[.10+.06*r(),.04+.025*r(),.035+.025*r()],z=.22+.08*r(),phi=(r()-.5)*.7;
 const a0=[-.45,0,z],a1=[.45,0,z],b0=[.1,.68,z],b1=[-.1,.68,z],s0=[-.4,-.75,z],s1=[.55,-.75,z],ballR=.06+.03*r();
 let A=piece(a0,a1,h,rotation(phi)),B=piece(b0,b1,k,rotation(-phi)),S={p0:s0,p1:s1,radius:ballR,error:0};let certified=true,forbidden=true;
 if(view===1){S={...S,p0:[.36,0,z],p1:[-.36,0,z]};} // collision during motion
 if(view===2){B=piece([.45,0,z],[-.45,0,z],k,rotation(-phi));} // feet cross
 if(view===3){A=piece([-.45,0,z],[.45,0,-.08],h,rotation(phi));} // floor
 if(view===4){A=piece([-.45,0,z],[.45,0,z],h);S={...S,p0:[0,h[1]+ballR,z],p1:[0,h[1]+ballR,z]};} // grazing
 if(view===5){A.centerError=.008;A.angleError=.15;S={...S,p0:[0,h[1]+ballR+.015,z],p1:[0,h[1]+ballR+.015,z],error:.03};} // mixed envelope
 if(view===6){A.centerError=.002;A.angleError=.025;B.centerError=.003;S.error=.008;} // robust clear
 if(view===7){A.centerError=.002;A.angleError=.015;S={...S,p0:[.36,0,z],p1:[-.36,0,z],error:.006};} // robust reject
 if(view===8){certified=false;}
 if(view===9){forbidden=false;}
 if(view===10){A=piece([-.45,0,z],[.45,0,z],h,basis,0,0,null);S={...S,p0:[.36,0,z],p1:[-.36,0,z]};} // no inner witness
 if(view===11){A=piece([-.45,0,z],[.45,0,z],h);B=piece([.45,h[1]+k[1],z],[-.45,h[1]+k[1],z],k,rotation(1e-9));} // uncertain grazing axes
 if(view===12){A.centerError=.09;A.angleError=.25;A.p1[2]=h[2]+.015;} // floor unknown
 if(view===13){A=piece([-.2,0,z],[.2,0,z],h,rotation(phi));B=piece([.7,.7,z],[-.1,.5,z],k,rotation(-phi));S={...S,p0:[.2,.07,z],p1:[-.2,.01,z]};}
 if(view===14){A=piece(a0,a1,h,rotation(phi,.4,.18));B=piece(b0,b1,k,rotation(-phi,.29,-.13));A.angleError=.05;B.angleError=.08;}
 if(view===15){A=piece([-.45,0,z],[.45,0,z],h,basis,0,0,h.map(x=>x*.75));S={...S,p0:[0,h[1]+ballR*.98,z],p1:[0,h[1]+ballR*.98,z]};} // outer-only overlap
 const R=rotation((r()-.5)*Math.PI,(r()-.5)*.7,(r()-.5)*.4),sign=rec.index%2?1:-1,shift=[10*(r()-.5),10*(r()-.5),4*(r()-.5)],V=x=>apply(R,[sign*x[0],x[1],x[2]]),P=x=>add(V(x),shift);
 const slice=(p,i)=>piece(P(lerp(p.p0,p.p1,i/count)),P(lerp(p.p0,p.p1,(i+1)/count)),p.outer,p.axes.map(V),p.centerError,p.angleError,p.inner);
 const segments=Array.from({length:count},(_,i)=>{
  const sideA=[slice(A,i)],sideB=[slice(B,i)];
  // Independent holdout: unions of three rather than two pieces, distinct
  // shape scales and offsets. Missing inner bounds are preserved.
  if(view!==4&&view!==11&&view!==15)for(let j=0;j<(hold?2:1);j++){
   const offset=[(j?-.6:.6),0,.22].map((x,k)=>x*A.outer[k]);
   const off2=[(j?-.55:.55),0,.18].map((x,k)=>x*B.outer[k]);
   const ext=(p,off)=>piece(add(p.p0,apply(p.axes,off)),add(p.p1,apply(p.axes,off)),p.outer.map(x=>x*.45),p.axes,p.centerError,p.angleError,p.inner?p.inner.map(x=>x*.45):null);
   sideA.push(slice(ext(A,offset),i));sideB.push(slice(ext(B,off2),i));
  }
  return {dt:(.3+.5*r())/count,feet:[sideA,sideB],ball:{...S,p0:P(lerp(S.p0,S.p1,i/count)),p1:P(lerp(S.p0,S.p1,(i+1)/count))}};
 });
 return {knownSimultaneousCoverage:true,certifiedShapeBounds:true,certifiedMotionBounds:certified,noNewBallContact:forbidden,groundNormal:V([0,0,1]),groundPoint:P([0,0,0]),floorBand:.002,segments};
}
function cost(w){return w.dot+w.axes+w.intervals+w.quadratics+w.distanceTests+w.floorTests+w.ballPairs+w.footPairs+w.segments+w.boundAxes+w.witnessChecks;}
function evaluate({mode},rec){
 if(![0,1,2,3,4].includes(mode)||!Number.isSafeInteger(rec.seed)||!Number.isInteger(rec.index)||![0,1].includes(rec.family))return {ok:false,loss:1e9};
 const rows=Array.from({length:16},(_,view)=>{
  const f=fixture(rec,view),ref=check(f,0),q=mode?check(f,mode):ref;
  return {view,oracle:ref.kind,result:q.kind,oracleReason:ref.reason,reason:q.reason,oracleSegment:ref.segment,segment:q.segment,
   falseReject:Number(q.kind==='reject'&&ref.kind!=='reject'),falseClear:Number(q.kind==='clear'&&ref.kind!=='clear'),mismatch:Number(q.kind!==ref.kind||q.reason!==ref.reason||q.segment!==ref.segment),
   oracleWitness:ref.witness,witness:q.witness,oracleWork:ref.work,trialWork:q.work};
 });
 const sum=k=>rows.reduce((s,v)=>s+v[k],0),w=(side,k)=>rows.reduce((s,v)=>s+v[side][k],0),c=side=>rows.reduce((s,v)=>s+cost(v[side]),0);
 return {ok:sum('mismatch')===0,loss:c('trialWork')/Math.max(1,c('oracleWork')),views:rows.length,falseReject:sum('falseReject'),falseClear:sum('falseClear'),mismatches:sum('mismatch'),workProxy:c('trialWork'),referenceWorkProxy:c('oracleWork'),...Object.fromEntries(Object.keys(work()).flatMap(k=>[[k,w('trialWork',k)],['reference'+k[0].toUpperCase()+k.slice(1),w('oracleWork',k)]])),rows};
}
module.exports={check,evaluate,prepare,preparePiece,fixture,work,segmentBox,satSweep,ball,floor,piece,rotation,apply,add,sub,mul,dot,norm,cross,lerp,cost};
