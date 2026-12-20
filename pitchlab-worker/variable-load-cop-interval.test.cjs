'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict'),a=require('./adapters/variable-load-cop-interval.cjs'),t=require('./fixtures/variable-load-cop-interval.cjs'),queue=require('./queue.json');
const add=(x,y)=>[x[0]+y[0],x[1]+y[1]],sub=(x,y)=>[x[0]-y[0],x[1]-y[1]],mul=(p,k)=>[p[0]*k,p[1]*k],norm=x=>Math.hypot(...x);
const close=(x,y,tol=2e-7)=>assert.ok(Math.abs(x-y)<=tol,JSON.stringify({x,y,tol}));
const interval=(x,y,tol)=>{close(x[0],y[0],tol);close(x[1],y[1],tol);};
const fixture=view=>a.makeFixture(t.holdout[0],view);
const box=(l,r,b,u)=>[[l,b],[r,b],[r,u],[l,u]];
test('closed-form variable share interval and nearest target under slew, caps and fixed endpoints',()=>{
 const f={...fixture(0),patches:[box(-2,-1,-.5,.5),box(1,2,-.5,.5)],cop:[0,0],total:100,cap:[100,100],previous:.5,dt:1,slew:1,lower:0,upper:1,target:0};
 for(let mode=0;mode<3;mode++){
  const z=a.pipeline(f,mode);assert.equal(z.kind,'feasible');interval(z.range,[1/3,2/3]);close(z.selected,1/3);assert.ok(a.checkWitness(a.prepare(f),z.selected,z.witness).ok);
  const q=a.pipeline({...f,dt:.1,slew:.5,target:1,cap:[57,54]},mode);assert.equal(q.kind,'feasible');interval(q.range,[.46,.55]);close(q.selected,.55);
  const w=a.pipeline({...f,previous:.05,slew:.1,dt:.1},mode);assert.equal(w.kind,'empty');
  const c=a.pipeline({...f,previous:0,dt:0,cop:[1.5,0]},mode);assert.equal(c.kind,'feasible');interval(c.range,[0,0]);close(c.selected,0);
 }
});
test('independent cross-section pair hull certifies interval endpoints and samples outside interval',()=>{
 let checked=0;
 for(const recipe of t.holdout)for(let view=0;view<20;view++){
  const f=a.makeFixture(recipe,view),ctx=a.prepare(f),r=a.pipeline(f,2);
  if(r.kind!=='feasible')continue;
  const marginAt=alpha=>a.margin(a.hull(a.pairVertices(ctx,alpha).map(v=>v.s)));
  for(const alpha of [...r.range,r.selected]){assert.ok(alpha>=ctx.lo-1e-9&&alpha<=ctx.hi+1e-9);assert.ok(marginAt(alpha)>=-ctx.tol);checked++;}
  for(let i=0;i<=32;i++){
   const alpha=ctx.lo+(ctx.hi-ctx.lo)*i/32,m=marginAt(alpha),inside=alpha>=r.range[0]-1e-9&&alpha<=r.range[1]+1e-9;
   if(m>ctx.tol)assert.ok(inside);if(m < -ctx.tol)assert.ok(!inside);checked++;
  }
  // The requested alpha is projected onto a closed interval, not chosen
  // by replay, categorical technique, random or load teleportation.
  close(r.selected,Math.max(r.range[0],Math.min(r.range[1],f.target)),1e-10);
  assert.ok(a.checkWitness(ctx,r.selected,r.witness).ok);
 }
 assert.ok(checked>7000);
});
test('planar rotations, reflection, translation and exchanging physical foot roles',()=>{
 for(const recipe of t.holdout)for(let view=0;view<20;view++){
  const f=a.makeFixture(recipe,view),ref=a.exact(f);
  for(const sign of [-1,1]){
   const b=.47+.09*view,c=Math.cos(b),s=Math.sin(b),Q=([x,y])=>[c*x-s*y*sign,s*x+c*y*sign],world=p=>add(Q(p),[7.8,-14.6]);
   const g={...f,cop:world(f.cop),patches:f.patches.map(p=>p.map(world))};
   const p=a.pipeline(g,2);assert.equal(p.kind,ref.kind);
   if(ref.kind==='feasible'){interval(p.range,ref.range,2e-8);close(p.selected,ref.selected,2e-8);assert.ok(a.checkWitness(a.prepare(g),p.selected,p.witness).ok);}
   const swapped={...g,patches:g.patches.slice().reverse(),cap:g.cap.slice().reverse(),previous:1-g.previous,target:1-g.target,lower:1-g.upper,upper:1-g.lower};
   const z=a.pipeline(swapped,2);assert.equal(z.kind,ref.kind);
   if(ref.kind==='feasible'){interval(z.range,[1-ref.range[1],1-ref.range[0]],2e-8);close(z.selected,1-ref.selected,2e-8);assert.ok(a.checkWitness(a.prepare(swapped),z.selected,z.witness).ok);}
  }
 }
});
test('degenerate/unknown premises, parallel/equal supports, near-boundary exact fallback',()=>{
 const f=fixture(0);
 for(const k of ['fixedPatches','coplanar','knownCop','knownTotalNormal','knownPreviousLoad','knownSlew','knownCaps','sameReference']){
  const g={...f,[k]:false};for(let mode=0;mode<3;mode++){const r=a.pipeline(g,mode);assert.equal(r.kind,'unknown');assert.equal(r.witness,null);}
 }
 for(const patch of [{cap:{}},{cop:[NaN,0]},{total:0},{previous:1.2},{dt:-1},{slew:Infinity},{lower:.8,upper:.2},{patches:[[[0,0],[1,1],[2,2]],f.patches[1]]}]){
  const r=a.pipeline({...f,...patch},2);assert.equal(r.kind,'unknown');assert.equal(r.witness,null);
 }
 for(const [view,kind,reason] of [[9,'unknown','geometric-boundary'],[10,'unknown','geometric-boundary'],[14,'unknown','geometric-boundary'],[16,'feasible','lift-exact'],[17,'empty','range-hull'],[18,'unknown','degenerate-patch']]){
  const r=a.pipeline(fixture(view),2);assert.equal(r.kind,kind);assert.equal(r.reason,reason);assert.equal(r.actualCalls,1);
 }
 const g={...f,patches:[box(-1,1,-.5,.5),box(-1,1,-.5,.5)],cop:[0,0],previous:.5,lower:.25,upper:.75,dt:1,slew:1,target:.1,cap:[f.total,f.total]};
 const r=a.pipeline(g,2);assert.equal(r.kind,'feasible');interval(r.range,[.25,.75]);close(r.selected,.25);
 assert.equal(a.pipeline({...g,cop:[0,.5]},2).kind,'unknown');
 assert.equal(a.pipeline({...g,cop:[0,.8]},2).kind,'empty');
});
test('generated continuous CoP mixtures validate full variable load interval with distinct holdout shapes',()=>{
 let seed=9455557,rand=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};
 for(let k=0;k<240;k++){
  const f=a.makeFixture({seed:200000+k*7351,index:k},0),alpha=.02+.96*rand(),pressure=f.patches.map(poly=>{
   const w=poly.map(()=>.01+rand()),s=w.reduce((a,b)=>a+b,0);return poly.reduce((v,p,i)=>add(v,mul(p,w[i]/s)),[0,0]);
  });
  Object.assign(f,{cop:add(mul(pressure[0],alpha),mul(pressure[1],1-alpha)),previous:alpha,dt:.1,slew:.1+1.8*rand(),target:rand(),lower:Math.max(0,alpha-.15*rand()),upper:Math.min(1,alpha+.15*rand())});
  const r=a.exact(f),z=a.pipeline(f,2);assert.equal(r.kind,'feasible');assert.equal(z.kind,'feasible');interval(r.range,z.range,2e-8);close(r.selected,z.selected,2e-8);
  assert.ok(alpha>=z.range[0]-1e-8&&alpha<=z.range[1]+1e-8);assert.ok(a.checkWitness(a.prepare(f),z.selected,z.witness).ok);
 }
});
test('worker split guards, false classification, measured reduction and fallback cases',()=>{
 assert.equal(new Set([...t.training,...t.holdout].map(q=>q.seed)).size,40);
 for(const split of [t.training,t.holdout]){
  const agg=[0,1,2].map(mode=>split.reduce((n,fixture)=>{
   const z=a.evaluate({mode},fixture);assert.ok(z.ok,JSON.stringify(z));assert.equal(z.falseReject,0);assert.equal(z.falsePass,0);assert.equal(z.mismatches,0);assert.ok(z.maxRangeError<1e-7);assert.ok(z.maxSelectedError<1e-7);
   for(const row of z.rows){assert.equal(row.oracle,row.trial);assert.ok(row.witness.ok);}
   n.calls+=z.exactCalls;n.pairs+=z.pairVertices;n.triples+=z.triples;return n;
  },{calls:0,pairs:0,triples:0}));
  assert.equal(agg[0].calls,400);assert.ok(agg[1].calls<agg[0].calls);assert.ok(agg[2].calls<.6*agg[0].calls);assert.ok(agg[2].pairs<.75*agg[0].pairs);
  assert.ok(agg[2].triples>0&&agg[2].triples<.1*agg[0].triples);
 }
});
test('deterministic atomic queue admission or archive, no duplicated task',()=>{
 assert.deepEqual(a.evaluate({mode:2},t.holdout[0]),a.evaluate({mode:2},t.holdout[0]));
 const active=queue.tasks.filter(q=>q.id===t.id),done=(queue.completedTasks??[]).filter(q=>q.id===t.id);assert.equal(active.length+done.length,1);assert.deepEqual(active[0]??done[0],t);
 if(active.length){assert.equal(queue.tasks.length,1);assert.deepEqual(require('./task.json'),t);}
});
