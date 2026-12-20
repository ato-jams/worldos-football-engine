'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),P=require('./adapters/polynomial-pose-sweep.cjs'),G=require('./adapters/swept-path-geometry.cjs');
const {add,sub,mul,norm,dot,cross,lerp}=G;
const R=(s)=>()=>((s=(Math.imul(1664525,s)+1013904223)>>>0)/4294967296);
function evaluate(p,u){let z=0;for(let j=p.length-1;j>=0;j--)z=z*u+p[j];return z;}
const evalAll=(p,u)=>p.map(x=>evaluate(x,u));
// Independent explicit rigid point transform. No use of adapter axes or
// midpoint/center calculation; sign cancellation at zero is tested.
function world(p,pivots,x){
 const [px,py,pz,y,t]=p,k=pivots[t>=0?0:1];
 const xr=k+Math.cos(t)*(x[0]-k)-Math.sin(t)*x[2],yr=x[1],zr=Math.sin(t)*(x[0]-k)+Math.cos(t)*x[2];
 return [px+Math.cos(y)*xr-Math.sin(y)*yr,py+Math.sin(y)*xr+Math.cos(y)*yr,pz+zr];
}
function corners(h){
 const q=[];for(const x of [-h[0],h[0]])for(const y of [-h[1],h[1]])for(const z of [-h[2],h[2]])q.push([x,y,z]);return q;
}
function actual(f,u){
 const ball=evalAll(f.ball.p,u);
 const feet=f.feet.map(a=>{
  const p=evalAll(a.p,u);
  return a.pieces.map(s=>{
   const c=world(p,a.pivots,s.offset),axes=[0,1,2].map(i=>sub(world(p,a.pivots,add(s.offset,[0,1,2].map(j=>i===j?1:0))),c));
   const vertices=corners(s.outer).map(x=>world(p,a.pivots,add(s.offset,x)));
   return {c,axes,h:s.outer,vertices};
  });
 });
 return {ball,feet};
}
// Independent static oracle: vertex projections for floor and SAT, plus
// orthogonal clamping to the actual finite box for the sphere.
function staticOracle(f,u){
 const {ball,feet}=actual(f,u);let floor=Infinity,sphere=Infinity,inter=Infinity;
 for(const a of feet.flat()){
  for(const p of a.vertices)floor=Math.min(floor,dot(sub(p,f.groundPoint),f.groundNormal)+f.floorBand);
  const q=a.axes.map(n=>dot(sub(ball,a.c),n)),clamped=q.map((v,i)=>Math.max(-a.h[i],Math.min(a.h[i],v)));
  const distance=norm(sub(q,clamped));sphere=Math.min(sphere,distance-f.ball.radius);
 }
 for(const a of feet[0])for(const b of feet[1]){
  const axes=[...a.axes,...b.axes,...a.axes.flatMap(x=>b.axes.map(y=>cross(x,y)))].filter(x=>norm(x)>1e-8).map(x=>mul(x,1/norm(x)));
  let sep=-Infinity;
  for(const n of axes){
   const A=a.vertices.map(p=>dot(p,n)),B=b.vertices.map(p=>dot(p,n));
   sep=Math.max(sep,Math.min(...A)-Math.max(...B),Math.min(...B)-Math.max(...A));
  }
  inter=Math.min(inter,sep);
 }
 return {floor,sphere,inter};
}
function base(){
 const foot=(p,hh=[.15,.06,.07])=>({p,pivots:[0,0],pieces:[{offset:[0,0,0],outer:hh,inner:hh}]});
 return {certifiedPolynomialExecution:true,certifiedShapeBounds:true,knownSimultaneousCoverage:true,noNewBallContact:true,T:.7,feet:[foot([[0],[0],[.35],[0],[0]]),foot([[0],[1],[.35],[0],[0]])],ball:{p:[[1],[0],[.35]],radius:.08},groundPoint:[0,0,0],groundNormal:[0,0,1],floorBand:.002};
}
test('power to degree-elevated Bernstein basis, independent Horner; subdivision has correct domain',()=>{
 const r=R(972197);for(let j=0;j<300;j++){
  const n=1+Math.floor(12*r()),p=Array.from({length:1+Math.floor((n+1)*r())},()=>12*(r()-.5));
  const q=P.toBernstein(p,n),[l,z]=P.split(q);
  function evaluateBern(b,u){let z=0;for(let i=0;i<b.length;i++){let C=1;for(let k=1;k<=i;k++)C*=((b.length-k)/k);z+=b[i]*C*u**i*(1-u)**(b.length-1-i);}return z;}
  for(let k=0;k<10;k++){
   const u=r();assert.ok(Math.abs(evaluateBern(q,u)-evaluate(p,u))<1e-9);assert.ok(Math.abs(evaluateBern(l,u)-evaluate(p,u*.5))<1e-9);assert.ok(Math.abs(evaluateBern(z,u)-evaluate(p,.5+u*.5))<1e-9);
  }
 }
});
test('endpoint PVA independent differentiation, including initial and final accelerations',()=>{
 const r=R(1823);for(let i=0;i<100;i++){
  const q=Array.from({length:6},()=>10*(r()-.5)),p=P.quintic(...q),v=p.slice(1).map((x,i)=>x*(i+1)),a=v.slice(1).map((x,i)=>x*(i+1));
  for(const [j,b] of [[0,p],[1,v],[2,a]])for(const t of [0,1])assert.ok(Math.abs(evaluate(b,t)-q[t*3+j])<1e-10);
 }
});
test('continuous center and angular bounds include all observed corners in arbitrary subdivisions, pivot signs and accelerated paths',()=>{
 const r=R(87312);let samples=0;
 for(let i=0;i<100;i++){
  const f=P.fixture({seed:Math.floor(r()*2**30),index:i,family:i%2},i%12);
  if(!f.certifiedPolynomialExecution||!f.knownSimultaneousCoverage)continue;
  const w=P.work(),B=P.prepare(f,w);assert.ok(B);
  function rec(B,lo,hi,k){
   if(k){const [a,b]=P.splitAll(B,w),m=(lo+hi)/2;rec(a,lo,m,k-1);rec(b,m,hi,k-1);return;}
   const env=P.intervalEnvelope(f,B,w);if(!env)return;
   const s=env.segments[0];
   for(let j=0;j<12;j++){
    const u=j===0?0:j===1?1:r(),t=lo+(hi-lo)*u,real=actual(f,t);
    assert.ok(norm(sub(real.ball,lerp(s.ball.p0,s.ball.p1,u)))<=s.ball.error+1e-10);
    for(let side=0;side<2;side++)for(let n=0;n<s.feet[side].length;n++){
     const a=s.feet[side][n],b=real.feet[side][n],orig=f.feet[side].pieces[n],cp=lerp(a.p0,a.p1,u),delta=a.centerError+2*norm(a.outer)*Math.sin(a.angleError/2);
     assert.ok(norm(sub(cp,b.c))<=a.centerError+1e-10);
     const angle=Math.acos(Math.max(-1,Math.min(1,(a.axes.reduce((z,n,i)=>z+dot(n,b.axes[i]),0)-1)/2)));
     assert.ok(angle<=a.angleError+2e-7);
     for(const q of corners(orig.outer)){
      const p=world(evalAll(f.feet[side].p,t),f.feet[side].pivots,add(orig.offset,q)),nom=a.axes.reduce((v,n,i)=>add(v,mul(n,q[i])),cp);
      assert.ok(norm(sub(p,nom))<=delta+1e-9);
      samples++;
     }
    }
   }
  }rec(B,0,1,3);
 }
 assert.ok(samples>100000);
});
test('positive endpoint gaps do not certify a parabolic ball path crossing the stationary shoe',()=>{
 const f=base();f.ball.p=[[.6,-2.4,2.4],[0],[.35]];
 assert.ok(staticOracle(f,0).sphere>.3&&staticOracle(f,1).sphere>.3);
 assert.ok(staticOracle(f,.5).sphere<-.07);
 for(let m=0;m<4;m++){
  const q=P.certify(f,5,m);assert.equal(q.kind,'reject');assert.equal(q.reason,'ball');assert.ok(staticOracle(f,q.witness).sphere<0);
 }
});
test('pure yaw turn reaches ball although both endpoints miss, no linear angle assumption',()=>{
 const f=base();f.feet[0].pieces[0]={offset:[0,0,0],outer:[.28,.045,.055],inner:[.28,.045,.055]};
 f.feet[0].p[3]=[-.8,3.2,-3.2];f.ball.p=[[.24],[0],[.35]];f.ball.radius=.055;
 assert.ok(staticOracle(f,0).sphere>.03&&staticOracle(f,1).sphere>.03&&staticOracle(f,.5).sphere<-.04);
 for(let m=0;m<4;m++){const q=P.certify(f,6,m);assert.equal(q.kind,'reject');assert.ok(staticOracle(f,q.witness).sphere<0);}
});
test('pitch crosses zero continuously with opposite pivots; contains nonlinear center excursion',()=>{
 const f=base(),a=f.feet[0];a.p[4]=[-.3,.60];a.pivots=[.14,-.10];a.pieces[0].offset=[.06,.01,.03];
 const x=a.pieces[0].offset;
 assert.ok(norm(sub(world(evalAll(a.p,.5-1e-8),a.pivots,x),world(evalAll(a.p,.5+1e-8),a.pivots,x)))<1e-8);
 const B=P.prepare(f),s=P.intervalEnvelope(f,B).segments[0].feet[0][0];
 assert.ok(s.centerError>.02);
 assert.ok(s.angleError>=.3);
});
test('accelerated floor crossing and simultaneous foot-foot crossing produce strict actual witnesses',()=>{
 const f=base();f.feet[0].p[2]=[.35,-2,2];
 let q=P.certify(f,5,2);assert.equal(q.kind,'reject');assert.equal(q.reason,'floor');assert.ok(staticOracle(f,q.witness).floor<0);
 f.feet[0].p[2]=[.35];f.feet[1].p[1]=[1,-4,4];
 q=P.certify(f,5,2);assert.equal(q.kind,'reject');assert.equal(q.reason,'inter-foot');assert.ok(staticOracle(f,q.witness).inter<0);
});
test('missing premise, shape or bad angle is not a clear; grazing remains unknown',()=>{
 for(const key of ['certifiedPolynomialExecution','certifiedShapeBounds','knownSimultaneousCoverage','noNewBallContact']){
  const f=base();f[key]=false;assert.equal(P.certify(f,4,2).kind,'unknown');
 }
 const f=base();f.ball.p=[[0],[.14],[.35]];
 assert.equal(P.certify(f,5,2).kind,'unknown');
 f.ball.p=[[0],[0],[.35]];f.feet[0].pieces[0].inner=null;assert.equal(P.certify(f,5,2).kind,'unknown');
 f.feet[0].p[4]=[2];assert.equal(P.certify(f,4,2).kind,'unknown');
 const b=base();b.ball.p[0]=[Infinity];assert.equal(P.certify(b,4,2).kind,'unknown');
});
test('certified stationary and comfortably clear accelerated paths',()=>{
 const f=base();assert.equal(P.certify(f,4,3).kind,'clear');
 f.feet[0].p[0]=[-.4,.8,-.8,.4];f.feet[0].p[4]=[-.15,.30];f.feet[0].pivots=[.10,-.06];
 assert.equal(P.certify(f,5,2).kind,'clear');
});
test('profile parity and actual strict witness oracle, independent holdout geometry; sample checks only falsify clear',()=>{
 const counts={},r=R(632793);
 for(let fam=0;fam<2;fam++)for(let k=0;k<8;k++)for(let view=0;view<12;view++){
  const f=P.fixture({seed:Math.floor(r()*2**30),index:k,family:fam},view),depth=fam?4:3;
  const base=P.certify(f,depth,0);counts[base.kind]=(counts[base.kind]??0)+1;
  for(let m=1;m<4;m++){
   const q=P.certify(f,depth,m);
   if(m!==3)assert.equal(q.kind,base.kind,'equivalent uniform partition');
   // Adaptive may be inconclusive or certify an additional valid interval.
   // Any known clear vs known reject contradiction is a correctness defect.
   assert.ok(!(q.kind==='clear'&&base.kind==='reject'||q.kind==='reject'&&base.kind==='clear'));
   if(q.kind==='reject'){
    const a=staticOracle(f,q.witness),v=q.reason==='ball'?a.sphere:q.reason==='floor'?a.floor:a.inter;
    assert.ok(v<-1e-9,JSON.stringify({fam,k,view,m,q,a}));
   }
   if(q.kind==='clear')for(let j=0;j<=60;j++){const a=staticOracle(f,j/60);assert.ok(Math.min(a.floor,a.sphere,a.inter)>-1e-9,JSON.stringify({fam,k,view,m,j,a}));}
  }
 }
 assert.ok(counts.clear>20&&counts.reject>30&&counts.unknown>30);
});

test('worker measurement is strict JSON, including absent rejection witnesses',()=>{
 const rec={seed:637915,index:0,family:0};
 function jsonValue(v){return v===null||typeof v==='boolean'||typeof v==='string'||typeof v==='number'&&Number.isFinite(v)||Array.isArray(v)&&v.every(jsonValue)||v!==null&&typeof v==='object'&&Object.values(v).every(jsonValue);}
 for(let mode=0;mode<4;mode++){
  const a=P.evaluate({mode},rec);
  assert.ok(jsonValue(a));
  assert.deepEqual(JSON.parse(JSON.stringify(a)),a);
  assert.ok(a.rows.some(r=>r.result==='clear'&&r.witness===null));
  assert.ok(a.rows.some(r=>r.result==='unknown'&&r.witness===null));
  assert.ok(a.rows.some(r=>r.result==='reject'&&Number.isFinite(r.witness)));
 }
});
