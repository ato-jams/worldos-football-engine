'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict'),a=require('./adapters/variable-cop-com-friction.cjs'),s=require('./adapters/variable-load-cop-interval.cjs'),t=require('./fixtures/variable-cop-com-friction.cjs'),queue=require('./queue.json');
const add=(x,y)=>[x[0]+y[0],x[1]+y[1]],sub=(x,y)=>[x[0]-y[0],x[1]-y[1]],mul=(p,k)=>[p[0]*k,p[1]*k],dot=(a,b)=>a[0]*b[0]+a[1]*b[1],norm=x=>Math.hypot(...x),close=(x,y,tol=2e-7)=>assert.ok(Math.abs(x-y)<=tol,JSON.stringify({x,y,tol})),vecClose=(x,y,tol)=>close(norm(sub(x,y)),0,tol);
const fixture=v=>a.makeFixture(t.holdout[0],v),box=(l,r,b,u)=>[[l,b],[r,b],[r,u],[l,u]];
test('closed-form disk plus next-COM/capture active constraint; direct pressure share',()=>{
 const f=fixture(0);
 Object.assign(f,{p:[0,0],v:[0,0],drag:[0,0],moment:[0,0],h:1,mass:20,dt:.2,omega:4,mu:.1,load:{...f.load,total:100,cap:[100,100],previous:.5,slew:10,dt:.2,target:.65},patches:[box(-.2,.2,-.2,.2),box(-.2,.2,-.2,.2)],target:[-.2,.2],regions:[{kind:'position',normal:[1,0],anchor:[-.008,0]}]});
 // a=-5x, p'=-.1x. Restrict p'_x<=-.008 -> x>=.08.
 for(const mode of [0,1,2,3]){
  const z=a.pipeline(f,mode);assert.equal(z.kind,'nonempty');assert.equal(z.desired,'reject');vecClose(z.point,[.08,.06],1e-10);close(z.selected,.65);assert.ok(a.verify(a.prepare(f),z.point,z.selected,z.witness).ok);
  // capture'=p'+v'/omega=-.35x -> same restriction
  const g={...f,regions:[{kind:'capture',normal:[1,0],anchor:[-.028,0]}]},r=a.pipeline(g,mode);vecClose(r.point,[.08,.06],1e-10);
 }
});
test('rotations/reflections (moment axial), translations and swapped load roles',()=>{
 for(const recipe of t.holdout.slice(0,8))for(let view=0;view<20;view++){
  const f=a.makeFixture(recipe,view),ref=a.exact(f);
  for(const sign of [-1,1]){
   const b=.37+.11*view,c=Math.cos(b),s=Math.sin(b),Q=([x,y])=>[c*x-s*y*sign,s*x+c*y*sign],world=p=>add(Q(p),[9.1,-13.7]);
   const g={...f,p:world(f.p),v:Q(f.v),drag:Q(f.drag),moment:mul(Q(f.moment),sign),target:world(f.target),patches:f.patches.map(p=>p.map(world)),regions:f.regions.map(r=>({...r,normal:Q(r.normal),anchor:world(r.anchor)}))};
   const z=a.pipeline(g,3);assert.equal(z.kind,ref.kind);assert.equal(z.desired,ref.desired);
   if(ref.point){vecClose(z.point,Q(ref.point),2e-7);z.range.forEach((r,i)=>close(r,ref.range[i],2e-7));close(z.selected,ref.selected,2e-7);assert.ok(a.verify(a.prepare(g),z.point,z.selected,z.witness).ok);}
   const swap={...g,patches:g.patches.slice().reverse(),load:{...g.load,cap:g.load.cap.slice().reverse(),previous:1-g.load.previous,target:1-g.load.target,lower:1-g.load.upper,upper:1-g.load.lower}};
   const w=a.pipeline(swap,3);assert.equal(w.kind,ref.kind);assert.equal(w.desired,ref.desired);if(ref.point){vecClose(w.point,Q(ref.point),2e-7);close(w.range[0],1-ref.range[1],2e-7);close(w.range[1],1-ref.range[0],2e-7);close(w.selected,1-ref.selected,2e-7);}
  }
 }
});
function direct(f,ctx,x){
 const co=add(ctx.origin,x),F=mul(sub(ctx.origin,co),f.load.total/f.h),acc=add(mul(F,1/f.mass),f.drag),v=add(f.v,mul(acc,f.dt)),p=add(add(f.p,mul(f.v,f.dt)),mul(acc,.5*f.dt*f.dt)),c=add(p,mul(v,1/f.omega));
 return norm(F)<=f.mu*f.load.total+1e-6&&f.regions.every(r=>dot(r.normal,sub(r.kind==='position'?p:c,r.anchor))<=1e-8);
}
test('nearest CoP variational inequality using independently generated feasible pressure mixtures and live equation substitution',()=>{
 let seed=73919,rand=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;},checked=0;
 for(const recipe of t.holdout)for(let view of [0,1,2,3,4,5,12,13,17,19]){
  const f=a.makeFixture(recipe,view),ctx=a.prepare(f),r=a.pipeline(f,3);
  if(!r.point)continue;
  assert.ok(direct(f,ctx,r.point));assert.ok(a.verify(ctx,r.point,r.selected,r.witness).ok);
  for(let i=0;i<160;i++){
   const alpha=ctx.sh.lo+(ctx.sh.hi-ctx.sh.lo)*rand(),c=f.patches.map(poly=>{const w=poly.map(()=>.001+rand()),z=w.reduce((a,b)=>a+b,0);return poly.reduce((s,p,k)=>add(s,mul(p,w[k]/z)),[0,0]);});
   const x=sub(add(mul(c[0],alpha),mul(c[1],1-alpha)),ctx.origin);
   if(!direct(f,ctx,x))continue;
   assert.ok(dot(sub(ctx.q,r.point),sub(x,r.point))<=2e-7,JSON.stringify({view,alpha}));checked++;
  }
 }
 assert.ok(checked>4000);
});
test('unknown premises, tangent and coupled disjointness retain exact/unknown path',()=>{
 const f=fixture(0);
 for(const flag of ['sameMomentReference','knownRollPitchMoment','knownComState','knownAccelerationOffset','trapezoidUpdate','constantWithinStepAcceleration','knownCaptureRate','commonIsotropicFriction','independentPressureShear','noYawConstraint','knownNextRegions']){
  const q={...f,[flag]:false};for(let mode=0;mode<4;mode++){const r=a.pipeline(q,mode);assert.equal(r.kind,'unknown');assert.equal(r.point,null);}
 }
 for(const q of [{omega:0},{mu:-1},{mass:0},{dt:0},{regions:[{kind:'capture',normal:[0,0],anchor:[0,0]}]},{moment:[NaN,0]},{load:{...f.load,knownPreviousLoad:false}},{patches:[[[0,0],[0,0],[0,0]],f.patches[1]]}]){
  const r=a.pipeline({...f,...q},3);assert.equal(r.kind,'unknown');assert.equal(r.point,null);
 }
 for(const [v,kind,reason] of [[8,'empty','cheap-disjoint'],[9,'empty','cheap-disjoint'],[10,'empty','cheap-disjoint'],[11,'unknown','boundary-unknown'],[15,'empty','merged-region-empty'],[18,'unknown','boundary-unknown']]){
  const r=a.pipeline(fixture(v),3);assert.equal(r.kind,kind);assert.equal(r.reason,reason);if(kind==='unknown')assert.equal(r.actualCalls,1);
 }
 const r=a.pipeline(fixture(16),3);assert.equal(r.kind,'nonempty');vecClose(r.point,[0,0],1e-10);
 for(const view of [13,19])assert.equal(a.pipeline(fixture(view),3).actualCalls,1);
});
test('merged candidate pressure hull and actual share/region guards preserve classifications on independent seed splits',()=>{
 assert.equal(new Set([...t.training,...t.holdout].map(q=>q.seed)).size,40);
 for(const split of [t.training,t.holdout]){
  const agg=[0,1,2,3].map(mode=>split.reduce((n,fixture)=>{
   const z=a.evaluate({mode},fixture);assert.ok(z.ok,JSON.stringify(z));assert.equal(z.falseReject,0);assert.equal(z.falsePass,0);assert.equal(z.mismatches,0);assert.ok(z.maxPointError<1e-7);assert.ok(z.maxRangeError<1e-7);assert.ok(z.maxSelectedError<1e-7);
   for(const row of z.rows){assert.equal(row.oracle,row.trial);assert.equal(row.oracleDesired,row.trialDesired);assert.ok(row.witness.ok);}
   n.calls+=z.exactCalls;n.pairs+=z.pairs;n.triples+=z.triples;n.edges+=z.edges;return n;
  },{calls:0,pairs:0,triples:0,edges:0}));
  assert.equal(agg[0].calls,400);assert.ok(agg[1].calls<agg[0].calls);assert.ok(agg[2].calls<agg[1].calls);assert.ok(agg[3].calls<.5*agg[0].calls);assert.ok(agg[3].pairs<.6*agg[0].pairs);
  assert.ok(agg[3].triples>0&&agg[3].triples<.4*agg[0].triples);assert.ok(agg[3].edges>0);
 }
});
test('fresh continuous inputs and direct forward guard compare with full exact polygon',()=>{
 let seed=893293,rand=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};
 for(let i=0;i<200;i++){
  const f=a.makeFixture({seed:300000+i*581,index:i},0),ctx=a.prepare(f),q=[(rand()-.5)*.6,(rand()-.5)*.25];
  f.target=add(ctx.origin,q);f.load.target=rand();f.mu=.02+.5*rand();f.load.previous=.2+.6*rand();f.load.slew=.1+3*rand();
  if(i%2){const u=[Math.cos(i),Math.sin(i)],kind=i%3?'position':'capture',base=kind==='position'?ctx.baseP:ctx.baseC,coeff=kind==='position'?ctx.pc:ctx.cc;f.regions.push({kind,normal:mul(u,-1),anchor:add(base,mul(u,-coeff*(rand()-.5)*.2))});}
  const r=a.exact(f),z=a.pipeline(f,3);assert.equal(z.kind,r.kind);assert.equal(z.desired,r.desired);
  if(r.point){vecClose(z.point,r.point,1e-6);assert.ok(direct(f,a.prepare(f),z.point));assert.ok(a.verify(a.prepare(f),z.point,z.selected,z.witness).ok);}
 }
});
test('deterministic and single active or archived task, unchanged task content',()=>{
 assert.deepEqual(a.evaluate({mode:3},t.holdout[0]),a.evaluate({mode:3},t.holdout[0]));
 const active=queue.tasks.filter(q=>q.id===t.id),done=(queue.completedTasks??[]).filter(q=>q.id===t.id);assert.equal(active.length+done.length,1);assert.deepEqual(active[0]??done[0],t);
 if(active.length){assert.equal(queue.tasks.length,1);assert.deepEqual(require('./task.json'),t);}
});
