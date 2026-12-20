'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const M=require('./adapters/mesh-surface-bridge.cjs'),P=require('./adapters/polynomial-pose-sweep.cjs'),G=require('./adapters/swept-path-geometry.cjs');
const {add,sub,mul,dot,norm,cross}=G;
const rng=seed=>()=>((seed=(Math.imul(1664525,seed)+1013904223)>>>0)/2**32);
function box(){
 const bottom=[[-.13,-.08,.012],[.13,-.08,.012],[.13,.08,.012],[-.13,.08,.012]],top=bottom.map(p=>[p[0],p[1],.132]);
 return {bottom,top,faces:M.fanFaces(4)};
}
const check=()=>M.validate(box());
function corners(h){const x=[];for(const a of [-h[0],h[0]])for(const b of [-h[1],h[1]])for(const c of [-h[2],h[2]])x.push([a,b,c]);return x;}
test('strict closed convex column fan permits either order, but rejects wrong or uncertain mesh topology',()=>{
 assert.ok(check());let m=box();m.faces=m.faces.map(x=>[...x].reverse()).reverse();assert.ok(M.validate(m));
 for(const change of [
  m=>m.bottom.push(m.bottom[0]),m=>m.top[0][0]+=.001,m=>m.top[1][2]=m.bottom[1][2],
  m=>m.faces.pop(),m=>m.faces[0]=m.faces[1],m=>m.faces[0][2]=9,m=>m.faces.push([0,1,2]),
  m=>{m.bottom[0][2]+=.003;},m=>{for(const a of [m.bottom,m.top]){[a[1],a[2]]=[a[2],a[1]]}},
  m=>{for(const a of [m.bottom,m.top])a[1]=[-.09,.02,a[1][2]];},
  m=>{for(const a of [m.bottom,m.top])a[1]=[0,0,a[1][2]];},
  m=>m.bottom[0][0]=NaN,
 ]){m=box();change(m);assert.equal(M.validate(m),null);}
});
test('solid graph and same-centre inner/outer boxes verified independently over synthetic varying fan roof and reversed order',()=>{
 const r=rng(92543);
 for(let j=0;j<100;j++){
  const mesh=M.validate(M.syntheticMesh({seed:Math.floor(r()*2**31),family:j%2,index:j}));assert.ok(mesh);
  const {piece,b,t,n}=mesh,d=piece.offset;
  function inPolygon(q){let inside=false;for(let i=0,l=n-1;i<n;l=i++){const a=b[i],c=b[l];if((a[1]>q[1])!==(c[1]>q[1])&&q[0]<(c[0]-a[0])*(q[1]-a[1])/(c[1]-a[1])+a[0])inside=!inside;}return inside;}
  for(const q of corners(piece.inner)){const x=add(d,q);assert.ok(inPolygon(x));assert.ok(x[2]>b[0][2]);assert.ok(x[2]<Math.min(...t.map(v=>v[2])));}
  for(const v of [...b,...t])for(let i=0;i<3;i++)assert.ok(Math.abs(v[i]-d[i])<piece.outer[i]);
  // Arbitrary samples in the triangle-fan prisms; all outer-contained.
  for(let k=0;k<20;k++){
   const i=1+Math.floor(r()*(n-2)),u=r(),v=r()*(1-u),w=1-u-v,y=r();
   const base=add(add(mul(b[0],u),mul(b[i],v)),mul(b[i+1],w)),roof=add(add(mul(t[0],u),mul(t[i],v)),mul(t[i+1],w)),x=G.lerp(base,roof,y);
   assert.ok(M.solidInside(mesh,x,M.work()));for(let f=0;f<3;f++)assert.ok(Math.abs(x[f]-d[f])<piece.outer[f]);
  }
 }
});
test('rectangular closed shape exact distance independent analytic surface/solid oracle; solid containment is not boundary contact',()=>{
 const mesh=check(),r=rng(87347),d=mesh.piece.offset;
 for(let i=0;i<1000;i++){
  const p=[.5*(r()-.5),.4*(r()-.5),.3*r()],x=sub(p,d),h=[.13,.08,.06],outside=x.some((v,j)=>Math.abs(v)>h[j]);
  const expect=outside?norm(x.map((v,j)=>Math.max(0,Math.abs(v)-h[j]))):Math.min(...x.map((v,j)=>h[j]-Math.abs(v)));
  const s=M.nearest(mesh,p,false,0,M.work()),v=M.nearest(mesh,p,true,0,M.work());
  assert.ok(Math.abs(Math.sqrt(s.d2)-expect)<1e-12);assert.ok(Math.abs(Math.sqrt(v.d2)-(outside?expect:0))<1e-12);
 }
 assert.ok(Math.sqrt(M.nearest(mesh,d,false,0,M.work()).d2)>.02);
 assert.equal(M.nearest(mesh,d,true,0,M.work()).d2,0);
});
test('exact nearest result, index and squared distance identical with flat and tree pruning over arbitrary points / both contracts',()=>{
 const r=rng(16273);
 for(let j=0;j<45;j++){
  const mesh=M.validate(M.syntheticMesh({seed:Math.floor(r()*2**31),family:j%2,index:j})),w=M.work(),trees=[null,null,M.build(mesh.triangles,2,w),M.build(mesh.triangles,4,w)];
  for(let k=0;k<65;k++){
   const p=[r()-.5,r()-.5,.4*(r()-.2)];
   for(const solid of [false,true]){
    const expected=M.nearest(mesh,p,solid,0,w);
    for(let mode=1;mode<4;mode++)assert.deepEqual(M.nearest(mesh,p,solid,mode,w,trees[mode]),expected);
   }
  }
 }
});
test('pivot sign, free sole, rigid translation and rotation: independently expanded point transform maps to exact local point',()=>{
 const r=rng(73127);
 for(let k=0;k<1000;k++){
  const p=[r()-.5,r()-.5,.4,r()*6-3,r()*Math.PI-Math.PI/2],pivots=k%2?[0,0]:[-.11,.13],x=[r()*.22-.11,r()*.18-.09,r()*.1];
  const [a,b,z,y,t]=p,pk=pivots[t>=0?0:1],xx=pk+Math.cos(t)*(x[0]-pk)-Math.sin(t)*x[2],zz=Math.sin(t)*(x[0]-pk)+Math.cos(t)*x[2];
  const world=[a+Math.cos(y)*xx-Math.sin(y)*x[1],b+Math.sin(y)*xx+Math.cos(y)*x[1],z+zz];
  assert.ok(norm(sub(M.localPoint(p,pivots,world),x))<1e-12);
 }
});
test('polynomial envelope admits validated geometry only; surface overlap cannot be inferred from the solid-only rejection',()=>{
 const m=check(),a=M.asPolynomialFoot(m,[[0],[0],[.35],[0],[0]],[-.1,.1],'plant','plant');
 assert.ok(a);assert.equal(M.asPolynomialFoot(m,a.p,a.pivots,'free','plant'),null);assert.equal(M.asPolynomialFoot(null,a.p,a.pivots,'plant','plant'),null);
 const b=M.asPolynomialFoot(m,[[0],[1],[.35],[0],[0]],[-.1,.1],'plant','plant');
 const f={certifiedPolynomialExecution:true,certifiedShapeBounds:true,knownSimultaneousCoverage:true,noNewBallContact:true,T:1,feet:[a,b],ball:{p:[[0],[0],[.35+m.piece.offset[2]]],radius:.01},groundPoint:[0,0,0],groundNormal:[0,0,1],floorBand:.001};
 const r=P.certify(f,2,1);assert.equal(r.kind,'reject');assert.equal(r.reason,'ball');assert.equal(M.admitPolynomial(r,'solid').kind,'reject');assert.equal(M.admitPolynomial(r,'surface').kind,'unknown');
 f.ball.p[1]=[-2];const q=P.certify(f,2,1);assert.equal(q.kind,'clear');assert.equal(M.admitPolynomial(q,'surface').kind,'clear');
});
test('uniform exact-surface clearance parity across moving poses, strict witness check, invalid pivot-mode transition unknown',()=>{
 const r=rng(94331);
 for(let i=0;i<14;i++){
  const mesh=M.validate(M.syntheticMesh({seed:Math.floor(r()*2**30),family:i%2,index:i})),w=M.work(),trees=[null,null,M.build(mesh.triangles,2,w),M.build(mesh.triangles,4,w)];
  for(let j=0;j<12;j++){
   const q=M.syntheticQuery({seed:i*924+812,family:i%2,index:i},j,mesh),ref=M.sweep(mesh,q,0,w);
   for(let m=1;m<4;m++)assert.deepEqual(M.sweep(mesh,q,m,w,trees[m]),ref);
   if(q.pivotMode!==q.endPivotMode){assert.equal(ref.kind,'unknown');continue;}
   const piv=q.pivotMode==='free'?[0,0]:q.pivots,actual=u=>{const local=M.localPoint(G.lerp(q.a,q.b,u),piv,G.lerp(q.ballA,q.ballB,u));return Math.sqrt(M.nearest(mesh,local,q.contract==='solid',0,w).d2)-q.radius;};
   if(ref.kind==='reject'){assert.ok(actual(ref.witness)<q.margin-1e-9);assert.equal(ref.gap,actual(ref.witness));}
   if(ref.kind==='clear')for(let k=0;k<=64;k++)assert.ok(actual(k/64)>=q.margin-1e-9); // falsification only
  }
 }
});
test('worker adapter exact serial JSON, deterministic repeated scores and explicit zero mismatch',()=>{
 const rec={seed:9173,index:3,family:1};
 for(let mode=0;mode<=3;mode++){const a=M.evaluate({mode},rec);assert.ok(a.ok);assert.equal(a.mismatches,0);assert.deepEqual(JSON.parse(JSON.stringify(a)),a);assert.deepEqual(a,M.evaluate({mode},rec));}
});
