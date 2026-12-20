'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict'),a=require('./adapters/weighted-cop-force-projection.cjs'),t=require('./fixtures/weighted-cop-force-projection.cjs'),queue=require('./queue.json');
const add=(x,y)=>x.map((v,i)=>v+y[i]),sub=(x,y)=>x.map((v,i)=>v-y[i]),mul=(x,k)=>x.map(v=>v*k),norm=x=>Math.hypot(...x),dot=(x,y)=>x.reduce((s,v,i)=>s+v*y[i],0);
const support=(poly,u)=>Math.max(...poly.map(p=>dot(u,p)));
const close=(x,y,tol)=>assert.ok(norm(sub(x,y))<=tol,JSON.stringify({x,y,tol}));
const fixture=(view=0)=>a.makeFixture(t.holdout[0],view);
test('known exact active sets and paired independent pressure/shear witness',()=>{
 const f=fixture();
 Object.assign(f,{patches:Array.from({length:2},()=>[[-1.2,-1.2],[-.8,-1.2],[-.8,-.2],[-1.2,-.2]]),p:[0,0],moment:[0,0],N:[.4,.6],mu:[1,1],cap:[1,1],h:1,query:[2,4]});
 const q=a.exact(f),r=a.pipeline(f,2);assert.equal(q.set,'nonempty');assert.equal(q.desired,'reject');assert.equal(r.reason,'exact');close(q.point,[.8,.6],1e-10);close(r.point,q.point,1e-10);assert.ok(a.decomposition(f,r.point).ok);
 for(const [view,reason,set,desired] of [[0,'identity','nonempty','pass'],[1,'disk-projection','nonempty','reject'],[2,'polygon-projection','nonempty','reject'],[4,'empty-intersection','empty','reject'],[5,'exact','nonempty','unknown'],[7,'normal-load','empty','reject'],[8,'unknown-premise','unknown','unknown'],[9,'exact','unknown','unknown'],[10,'disk-projection','nonempty','reject'],[11,'unknown-premise','unknown','unknown'],[13,'zero-total-normal','unknown','unknown'],[15,'exact','nonempty','unknown']]){
  const z=a.pipeline(fixture(view),2);
  assert.equal(z.reason,reason);assert.equal(z.set,set);assert.equal(z.desired,desired);if(z.point)assert.ok(a.decomposition(fixture(view),z.point).ok);
 }
});
test('edge merge support function matches sum of original patch supports across shapes and zero share',()=>{
 let cases=0;for(const recipe of [...t.training,...t.holdout])for(let view of [0,1,3,6,10,12,14,15]){
  const f=a.makeFixture(recipe,view),ctx=a.prepare(f);assert.equal(ctx.kind,'ok');
  const exact=a.pairHull(ctx),merged=a.edgeMerge(ctx);
  for(let i=0;i<64;i++){
   const theta=2*Math.PI*i/64,u=[Math.cos(theta),Math.sin(theta)],s=ctx.w.reduce((n,w,k)=>n+w*support(ctx.patches[k],u),0);
   assert.ok(Math.abs(s-support(exact.poly,u))<1e-10);
   assert.ok(Math.abs(s-support(merged.poly,u))<1e-10);
  }cases++;
 }assert.equal(cases,320);
});
test('orthogonal/mirror and translation equivariance incl axial roll/pitch moment',()=>{
 for(const recipe of t.holdout)for(let view=0;view<16;view++){
  const f=a.makeFixture(recipe,view),ref=a.exact(f);
  for(const parity of [-1,1]){
   const phi=.397+view*.07,co=Math.cos(phi),si=Math.sin(phi),Q=([x,y])=>[co*x-si*y*parity,si*x+co*y*parity],world=x=>add(Q(x),[13.37,-8.5]);
   const g={...f,patches:f.patches.map(p=>p.map(world)),p:world(f.p),query:Q(f.query),moment:mul(Q(f.moment),parity)};
   const r=a.pipeline(g,2);assert.equal(r.set,ref.set);assert.equal(r.desired,ref.desired);
   if(ref.point){assert.ok(r.point);close(r.point,Q(ref.point),2e-6);assert.ok(a.decomposition(g,r.point).ok);}else assert.equal(r.point,null);
  }
 }
});
test('nearest point variational inequality against independently generated feasible pressure mixtures',()=>{
 let compared=0;const rng=(()=>{let s=34891;return ()=>{s=(Math.imul(1664525,s)+1013904223)>>>0;return s/4294967296;};})();
 for(const recipe of t.holdout)for(let view of [0,1,2,3,6,12,14,15]){
  const f=a.makeFixture(recipe,view),z=a.exact(f),ctx=a.prepare(f);
  if(!z.point)continue;assert.ok(a.decomposition(f,z.point).ok);
  for(let i=0;i<256;i++){
   // Direct independent witness: convex mixture of each original patch.
   // Compute resultant F from the moment equation without using hulls,
   // projection functions, or the prepare() origin/scale.
   const c=f.patches.map(p=>{const x=p.map(()=>-Math.log(Math.max(1e-12,rng()))),s=x.reduce((u,v)=>u+v,0);return p.reduce((q,y,k)=>add(q,mul(y,x[k]/s)),[0,0]);});
   const N=f.N[0]+f.N[1],cp=add(mul(c[0],f.N[0]/N),mul(c[1],f.N[1]/N)),F=mul(sub(add(f.p,[-f.moment[1]/N,f.moment[0]/N]),cp),N/f.h);
   if(norm(F)>ctx.R)continue;const e=dot(sub(f.query,z.point),sub(F,z.point));
   assert.ok(e<=1e-7*Math.max(1,norm(f.query),norm(z.point),norm(F))**2,JSON.stringify({view,e}));compared++;
  }
 }
 assert.ok(compared>2000);
});
test('premise violations and ambiguous boundary cannot be admitted by shortcut',()=>{
 for(const k of ['fixedLoads','knownMoment','coplanar','isotropicFriction','knownPatches','sameReference','noCoupledYawConstraint']){
  const f=fixture();delete f[k];for(let mode=0;mode<3;mode++){const r=a.pipeline(f,mode);assert.equal(r.set,'unknown');assert.equal(r.desired,'unknown');assert.equal(r.point,null);}
 }
 for(const patch of [{query:[NaN,0]},{moment:[Infinity,0]},{h:0},{mu:[-1,.2]},{patches:[[[0,0],[1,1],[2,2]],fixture().patches[1]]},{N:[0,0]},{N:[.4,-1e-12]},{mu:[1e-20,1e-20]}]){
  const f={...fixture(),...patch};const r=a.pipeline(f,2);assert.equal(r.set,'unknown');assert.equal(r.desired,'unknown');assert.equal(r.point,null);
 }
 for(const view of [5,9,15]){const r=a.pipeline(fixture(view),2);assert.equal(r.actualCalls,1);assert.equal(r.desired,'unknown');}
});
test('worker split coverage, guards, exact-call and pair-vertex reductions',()=>{
 assert.equal(new Set([...t.training,...t.holdout].map(q=>q.seed)).size,40);
 for(const split of [t.training,t.holdout]){
  const sums=[0,1,2].map(mode=>split.reduce((n,fixture)=>{
   const z=a.evaluate({mode},fixture);assert.ok(z.ok,JSON.stringify(z));assert.equal(z.falseReject,0);assert.equal(z.falsePass,0);assert.ok(z.maxPointError<1e-6);
   for(const row of z.rows){assert.equal(row.oracleSet,row.trialSet);assert.equal(row.oracleDesired,row.trialDesired);assert.ok(row.witness.ok);}
   n.calls+=z.exactCalls;n.pairs+=z.pairVertices;n.boundary+=z.projectionBoundaryCandidates;return n;
  },{calls:0,pairs:0,boundary:0}));
  assert.equal(sums[0].calls,320);assert.ok(sums[2].calls<.7*sums[0].calls);assert.ok(sums[2].calls<sums[1].calls);assert.ok(sums[2].pairs<.5*sums[0].pairs);assert.ok(sums[2].boundary<.5*sums[0].boundary);
 }
});
test('atomic admission or archive retains a single completed task, not both',()=>{
 assert.deepEqual(a.evaluate({mode:2},t.holdout[0]),a.evaluate({mode:2},t.holdout[0]));
 const active=queue.tasks.filter(q=>q.id===t.id),arch=(queue.completedTasks||[]).filter(q=>q.id===t.id);
 assert.ok((active.length===1&&arch.length===0)||(active.length===0&&arch.length===1));
 if(active.length){assert.equal(queue.tasks.length,1);assert.deepEqual(active[0],t);assert.deepEqual(require('./task.json'),t);}
 if(arch.length){assert.deepEqual(arch[0],t);}
});
