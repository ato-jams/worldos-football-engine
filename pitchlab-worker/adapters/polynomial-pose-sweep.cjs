'use strict';
// Synthetic polynomial pose -> certified continuous swept OBB envelopes.
// This is a geometry adapter, not a planner or a human-motion model.
const G=require('./swept-path-geometry.cjs');
const {add,sub,mul,norm,lerp,dot,apply}=G;
const EPS=1e-8,MAX_DEG=14;
const finite=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const v3=(v,l=-5,h=5)=>Array.isArray(v)&&v.length===3&&v.every(x=>finite(x,l,h));
const poly=p=>Array.isArray(p)&&p.length>=1&&p.length<=MAX_DEG+1&&p.every(x=>finite(x,-3000,3000));
const pose=p=>Array.isArray(p)&&p.length===5&&p.every(poly);
const centerPath=p=>Array.isArray(p)&&p.length===3&&p.every(poly);
const work=()=>({conversionTerms:0,subdivisionLerps:0,envelopeControls:0,poseEvaluations:0,pieces:0,intervals:0,geometry:0,skippedIntervals:0});
function choose(n,k){let y=1;for(let i=1;i<=k;i++)y=y*(n-i+1)/i;return y;}
function toBernstein(p,n,w=work()){
 return Array.from({length:n+1},(_,k)=>{let b=0;for(let i=0;i<Math.min(p.length,k+1);i++){w.conversionTerms++;b+=p[i]*choose(k,i)/choose(n,i);}return b;});
}
function split(p,w=work()){
 let q=p.slice(),a=[q[0]],b=[q.at(-1)];
 while(q.length>1){q=q.slice(1).map((v,i)=>{w.subdivisionLerps++;return (q[i]+v)*.5;});a.push(q[0]);b.unshift(q.at(-1));}
 return [a,b];
}
function midpoint(p,w){return split(p,w)[0].at(-1);}
function pieceAxes(yaw,pitch){
 // Rz(yaw) Ry(-pitch); fixed local shape axes.
 const c=Math.cos(yaw),s=Math.sin(yaw),u=Math.cos(pitch),v=Math.sin(pitch);
 return [[c*u,s*u,v],[-s,c,0],[-c*v,-s*v,u]];
}
function center(p,shape,pivots,w=work()){
 w.poseEvaluations++;
 const [x,y,z,yaw,pitch]=p,k=pivots[pitch>=0?0:1],a=[k,0,0];
 const axis=[Math.cos(yaw)*k,Math.sin(yaw)*k,0];
 return add(add([x,y,z],axis),apply(pieceAxes(yaw,pitch),sub(shape.offset,a)));
}
function angularRadius(x,pivots){
 // Translation of the piece center induced by yaw and pitch.
 // The larger of the two pivot radii is safe across pitch sign changes,
 // since the two transforms agree exactly at pitch = 0.
 const p=pivots.map(k=>norm(sub(x,[k,0,0])));
 return {pitch:Math.max(...p),yaw:Math.max(...p.map((r,i)=>r+Math.abs(pivots[i])))};
}
function boundChord(B,w){
 // Bernstein controls of p(u) - ((1-u)p(0)+u p(1)).
 // Convexity bounds the vector norm by the largest residual control norm.
 const n=B[0].length-1;let e=0;
 for(let i=0;i<=n;i++){w.envelopeControls++;e=Math.max(e,norm(B.map(q=>q[i]-(q[0]+(q[n]-q[0])*i/n))));}
 return e+EPS;
}
function range(B,w){
 let lo=Infinity,hi=-Infinity;
 for(const x of B){w.envelopeControls++;lo=Math.min(lo,x);hi=Math.max(hi,x);}
 return [lo-EPS,hi+EPS];
}
function spanFrom(range,x){return Math.max(Math.abs(range[0]-x),Math.abs(range[1]-x));}
function envelopeFoot(B,foot,w){
 const n=B[0].length-1,A=B.map(x=>x[0]),Z=B.map(x=>x[n]),M=B.map(x=>midpoint(x,w));
 const pErr=boundChord(B.slice(0,3),w),yaw=range(B[3],w),pitch=range(B[4],w);
 if(pitch[0]<-Math.PI/2-EPS*2||pitch[1]>Math.PI/2+EPS*2)return null;
 const ayaw=spanFrom(yaw,M[3]),apitch=spanFrom(pitch,M[4]);
 const angleError=Math.min(Math.PI,ayaw+apitch+EPS);
 const axes=pieceAxes(M[3],M[4]);
 const pieces=foot.pieces.map(shape=>{
  w.pieces++;
  const R=angularRadius(shape.offset,foot.pivots);
  // Center curve F(t) is anchored at a piecewise pitch pivot and rotated.
  // For any s,t in this interval:
  // ||F(t)-F(s)|| <= R_yaw |yaw(t)-yaw(s)| + R_pitch |pitch(t)-pitch(s)|.
  // Therefore F(t) minus its endpoint chord is bounded by the same
  // expression using entire angular range, via triangle inequality.
  const centerError=pErr+R.yaw*(yaw[1]-yaw[0])+R.pitch*(pitch[1]-pitch[0])+EPS;
  return {p0:center(A,shape,foot.pivots,w),p1:center(Z,shape,foot.pivots,w),outer:shape.outer,inner:shape.inner,axes,centerError,angleError};
 });
 return pieces;
}
function prepare(f,w=work()){
 if(!f||![f.certifiedPolynomialExecution,f.certifiedShapeBounds,f.noNewBallContact,f.knownSimultaneousCoverage].every(v=>v===true)||!Array.isArray(f.feet)||f.feet.length!==2||!f.ball||!centerPath(f.ball.p)||!finite(f.ball.radius,.001,1)||!v3(f.groundPoint,-50,50)||!v3(f.groundNormal,-1,1)||Math.abs(norm(f.groundNormal)-1)>1e-11||!finite(f.floorBand,0,.2)||!finite(f.T,.001,10))return null;
 for(const a of f.feet){
  if(!a||!pose(a.p)||!Array.isArray(a.pivots)||a.pivots.length!==2||!a.pivots.every(x=>finite(x,-1,1))||!Array.isArray(a.pieces)||a.pieces.length<1||a.pieces.length>3)return null;
  for(const s of a.pieces)if(!s||!v3(s.offset,-1,1)||!v3(s.outer,1e-4,1)||!(s.inner===null||v3(s.inner,1e-4,1)&&s.inner.every((x,i)=>x<=s.outer[i])))return null;
 }
 const all=[...f.feet[0].p,...f.feet[1].p,...f.ball.p],n=Math.max(1,...all.map(p=>p.length-1));
 const B=all.map(p=>toBernstein(p,n,w));
 if(B.flat().some(x=>!finite(x,-100,100)))return null;
 return B;
}
function intervalEnvelope(f,B,w=work()){
 const n=B[0].length-1;
 const A=envelopeFoot(B.slice(0,5),f.feet[0],w),C=envelopeFoot(B.slice(5,10),f.feet[1],w);
 if(!A||!C)return null;
 const q=B.slice(10,13),e=boundChord(q,w);
 return {knownSimultaneousCoverage:true,certifiedShapeBounds:true,certifiedMotionBounds:true,noNewBallContact:true,
  groundPoint:f.groundPoint,groundNormal:f.groundNormal,floorBand:f.floorBand,
  // The subinterval is normalized. Only synchronized geometry matters.
  segments:[{dt:1,feet:[A,C],ball:{p0:q.map(x=>x[0]),p1:q.map(x=>x[n]),radius:f.ball.radius,error:e}}]};
}
function splitAll(B,w){
 const pairs=B.map(x=>split(x,w));return [pairs.map(x=>x[0]),pairs.map(x=>x[1])];
}
function certify(f,depth=4,mode=0){
 const w=work(),B=prepare(f,w);
 if(!B||!Number.isSafeInteger(depth)||depth<0||depth>8||![0,1,2,3].includes(mode))return {kind:'unknown',reason:'unknown-premise',w};
 // Baseline: uniform certified intervals; modes 1/2 optimize the same
 // uniform partition. Mode 3 adds adaptive subdivision and is checked
 // against uniform for verdict parity on registered artificial fixtures.
 const early=mode===1||mode===2||mode===3,geometric=mode===2||mode===3?4:0,adaptive=mode===3;
 function inspect(B,lo,hi){
  w.intervals++;
  const env=intervalEnvelope(f,B,w);
  if(!env)return {kind:'unknown',reason:'unknown-envelope',lo,hi};
  const r=G.check(env,geometric);w.geometry+=G.cost(r.work);
  return {kind:r.kind,reason:r.reason,lo,hi,witness:r.witness==null?null:lo+(hi-lo)*r.witness};
 }
 const choose=(a,b)=>a.kind==='reject'?a:b.kind==='reject'?b:a.kind==='unknown'?a:b.kind==='unknown'?b:{kind:'clear',reason:'path-geometry-only'};
 function rec(B,lo,hi,k){
  if(k===0)return inspect(B,lo,hi);
  if(adaptive){
   const v=inspect(B,lo,hi);
   if(v.kind!=='unknown'){w.skippedIntervals+=(1<<k);return v;}
  }
  const [a,b]=splitAll(B,w),m=(lo+hi)/2;
  const l=rec(a,lo,m,k-1);
  if(early&&l.kind==='reject'){w.skippedIntervals+=(1<<(k-1));return l;}
  const r=rec(b,m,hi,k-1);
  return choose(l,r);
 }
 return {...rec(B,0,1,depth),w};
}
function cost(w){return w.conversionTerms+w.subdivisionLerps+w.envelopeControls+w.poseEvaluations+w.pieces+w.intervals+w.geometry;}
const rng=seed=>()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};
function quintic(p0,v0,a0,p1,v1,a1){
 // Solve endpoint PVA in unit time, original public mathematical formula.
 const c=[p0,v0,a0/2],D=p1-c[0]-c[1]-c[2],V=v1-c[1]-2*c[2],A=a1-2*c[2];
 return [...c,10*D-4*V+A/2,-15*D+7*V-A,6*D-3*V+A/2];
}
function polyShift(p,a){const q=p.slice();q[0]+=a;return q;}
function polyScale(p,a){return p.map(x=>a*x);}
function polyAdd(a,b){return Array.from({length:Math.max(a.length,b.length)},(_,i)=>(a[i]??0)+(b[i]??0));}
function fixture(rec,view){
 const r=rng((rec.seed+Math.imul(view+1,45263))>>>0),hold=rec.family===1,sz=.8+.4*r();
 const h=[.16*sz,.09*sz,.06*sz],k=[.13*sz,.065*sz,.055*sz],z=.30+.08*r();
 const make=(p,hh,pivots)=>({p,pivots,pieces:[{offset:[.03,0,.07],outer:hh,inner:hh}]});
 let A=make([quintic(-.45,.1,.2,.45,.1,-.2),[0],[z],quintic(-.3,.3,0,.4,.2,-.1),quintic(-.16,.3,.2,.21,-.1,.2)],h,[.10,-.07]);
 let C=make([quintic(.2,-.1,0,-.2,-.1,0),[.75],[z],[-.2,.25],[.1,-.20]],k,[.07,-.08]);
 let ball={p:[quintic(.35,-.25,-.7,-.35,.15,-.3),[-.75],[z+.07]],radius:.085};
 let known=true,certified=true;
 if(view===1){ball.p[1]=[0];} // collision in interior
 if(view===2){C.p[0]=quintic(.45,-.2,0,-.45,-.2,0);C.p[1]=[0];} // feet cross
 if(view===3){A.p[2]=[z,-2.8,2.8];} // floor penetration, both ends above
 if(view===4){A.p=[[0],[0],[z],[0],[0,6.1,-6.1]];A.pivots=[0,0];ball.p=[[.06],[0],[z+.30]];} // varying pitch alone
 if(view===5){A.p=[[0],[0],[z],[0],[0]];A.pivots=[0,0];ball.p=[[.03],[h[1]+ball.radius],[z+.07]];} // exact grazing
 if(view===6){A.p=[[-.25,.50],[0],[z],[.1,.25],[.12,-.23]];ball.p=[[-.03,.03],[.16],[z+.02]];A.pieces[0].inner=null;} // unknown shape
 if(view===7){certified=false;}
 if(view===8){A.p[2]=[z,-.9,3.2,-4.6,2.3];ball.p[1]=[-.22,.2];}
 if(view===9){known=false;}
 if(view===10){C.p[0]=A.p[0].slice();C.p[1]=[.40,-1.60,1.60];} // interior crossing
 if(view===11){A.p[3]=quintic(-.8,.3,.1,.8,-.4,-.1);A.p[4]=quintic(.3,-.8,.2,-.2,.5,-.2);ball.p[1]=[.45,-.2,.35,-.3];}
 if(hold&&![4,5,6].includes(view)){
  // Independent higher-degree bump and second convex piece. Explicit
  // normalized-time polynomial; no external unknown perturbation.
  A.p[2]=polyAdd(A.p[2],polyScale([0,0,0,0,0,1,-3,3,-1],8*(r()-.3)));
  A.pieces.push({offset:[-.11,0,.065],outer:h.map(x=>.55*x),inner:h.map(x=>.50*x)});
  C.pieces.push({offset:[.10,0,.07],outer:k.map(x=>.60*x),inner:k.map(x=>.55*x)});
 }
 // Horizontal rigid rotation, translation and left-right reflection.
 // For reflection across y=0, yaw changes sign; pitch is unchanged.
 const sign=rec.index%2?1:-1,phi=(r()-.5)*2,cos=Math.cos(phi),sin=Math.sin(phi),shift=[r()-.5,r()-.5,.3*(r()-.5)];
 function xy(p){
  const x=p[0],y=polyScale(p[1],sign);
  return [polyShift(polyAdd(polyScale(x,cos),polyScale(y,-sin)),shift[0]),polyShift(polyAdd(polyScale(x,sin),polyScale(y,cos)),shift[1]),polyShift(p[2],shift[2])];
 }
 for(const foot of [A,C]){
  foot.p=[...xy(foot.p),polyShift(polyScale(foot.p[3],sign),phi),foot.p[4]];
  for(const s of foot.pieces)s.offset=[s.offset[0],s.offset[1]*sign,s.offset[2]];
 }
 ball.p=xy(ball.p);
 return {certifiedPolynomialExecution:certified,certifiedShapeBounds:true,knownSimultaneousCoverage:known,noNewBallContact:true,T:.35+.4*r(),feet:[A,C],ball,groundPoint:[0,0,shift[2]],groundNormal:[0,0,1],floorBand:.003};
}
function evaluate({mode},rec){
 if(![0,1,2,3].includes(mode)||!Number.isSafeInteger(rec.seed)||!Number.isInteger(rec.index)||![0,1].includes(rec.family))return {ok:false,loss:1e9};
 const rows=Array.from({length:12},(_,view)=>{
  const f=fixture(rec,view),depth=rec.family?4:3,ref=certify(f,depth,0),trial=mode?certify(f,depth,mode):ref;
  return {view,oracle:ref.kind,result:trial.kind,oracleReason:ref.reason,reason:trial.reason,oracleWitness:ref.witness??null,witness:trial.witness??null,
   falseReject:Number(trial.kind==='reject'&&ref.kind!=='reject'),falseClear:Number(trial.kind==='clear'&&ref.kind!=='clear'),mismatch:Number(trial.kind!==ref.kind),oracleWork:ref.w,trialWork:trial.w};
 });
 const sum=k=>rows.reduce((s,r)=>s+r[k],0),c=k=>rows.reduce((s,r)=>s+cost(r[k]),0);
 return {ok:sum('mismatch')===0,loss:c('trialWork')/Math.max(1,c('oracleWork')),views:rows.length,falseReject:sum('falseReject'),falseClear:sum('falseClear'),mismatches:sum('mismatch'),
 workProxy:c('trialWork'),referenceWorkProxy:c('oracleWork'),rows};
}
module.exports={work,toBernstein,split,splitAll,midpoint,pieceAxes,center,angularRadius,boundChord,prepare,intervalEnvelope,certify,cost,quintic,fixture,evaluate};
