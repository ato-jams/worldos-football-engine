'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const {solve,verify,prepareGeometry,geometryWork}=require('./adapters/capture-clip-box.cjs');
const {normalInputs}=require('./adapters/normal-capture-existence.cjs');
const {make,run,evaluate,same}=require('./adapters/prepared-support-prefix.cjs');
const recipes=require('./fixtures/prepared-support-prefix.cjs');
function input(f,N){
 const k=normalInputs(f,N);
 return k&&!k.blocked?{...f,N:k.N,lo:k.lo,hi:k.hi,cap:k.cap,wanted:k.wanted}:null;
}
test('complete/partial/unknown short-prefix paths exactly equal under both modes',()=>{
 const rec={...recipes.training[4],seed:1234181};
 const rows=make(rec);let valid=0,unknown=0,preparedHits=0;
 for(const {f,plans} of rows){
  const a=run(f,plans,0),b=run(f,plans,1);
  assert.ok(same(a.results,b.results));assert.equal(a.selected,b.selected);
  assert.equal(a.w.fullSteps,b.w.fullSteps);assert.equal(b.w.guardErrors,0);
  valid+=b.results.filter(x=>x.full).length;unknown+=b.results.filter(x=>!x.full).length;preparedHits+=b.w.hits;
 }
 assert.ok(valid>0&&unknown>0&&preparedHits>0);
});
test('ordered exact geometry token reuse includes force, cop, share, vertices and full guard output',()=>{
 let witness=0;
 for(const {f,plans} of make({...recipes.training[1],seed:8471231})){
  const S=input(f,plans[0].normal[0]);if(!S)continue;
  const t=prepareGeometry(S.feet),w=geometryWork(),a=solve(S,1,true),b=solve(S,1,true,t,w);
  assert.deepEqual(a,b);assert.deepEqual(verify(S,a.result),verify(S,b.result,t,w));assert.ok(w.hits>=1);witness+=+(a.result.state==='witness');
 }
 assert.ok(witness>0);
});
test('stale, reordered, tiny changed, substituted and malformed geometry cannot reuse old token',()=>{
 const S=make({...recipes.training[0],seed:3947281}).map(({f,plans})=>input(f,plans[0].normal[0])).find(x=>x&&solve(x,1).result.state==='witness');
 assert.ok(S);const token=prepareGeometry(S.feet);
 const edits=[
  f=>f.feet[0][0][0]+=Number.EPSILON,
  f=>f.feet.reverse(),
  f=>f.feet[0].reverse(),
  f=>f.feet[1][1][1]+=.003,
  f=>f.feet[0]=[],
  f=>f.feet[1][0][0]=NaN
 ];
 for(const edit of edits){
  const changed=structuredClone(S);edit(changed);
  // Ensure intended fault actually changed a floating value.
  if(same(changed.feet,S.feet))changed.feet[0][0][0]+=.00000001;
  const w=geometryWork(),a=solve(changed,1),b=solve(changed,1,false,token,w);
  assert.deepEqual(a,b);assert.equal(w.hits,0);assert.equal(w.misses,1);
 }
 assert.deepEqual(solve(S,1),solve(S,1,false,Object.freeze({})));
 assert.equal(prepareGeometry([[],[]]),null);
});
test('dynamic force, vertical state, pressure interval, limits and reference recomputed under a fixed token',()=>{
 const rows=make({...recipes.training[6],seed:3771593}),S=rows.map(({f,plans})=>input(f,plans[0].normal[0])).find(x=>x&&solve(x,1).result.state==='witness');
 assert.ok(S);const token=prepareGeometry(S.feet);let changed=0;
 const a=solve(S,1);
 for(let i=0;i<25;i++){
  const f={...S,p:S.p.map((v,j)=>v+(i-12)*.00025*(j?1:-1)),v:S.v.map(v=>v+(i-12)*.001),z:S.z+.001*i,N:S.N+3*i,zv:S.zv+.002*i,wanted:S.wanted.map(v=>v-.001*i),lo:Math.max(0,S.lo-.001*i),hi:Math.min(1,S.hi+.001*i),cap:S.cap+i};
  const y=solve(f,1),z=solve(f,1,false,token);assert.deepEqual(y,z);assert.deepEqual(verify(f,y.result),verify(f,z.result,token));changed+=+!same(a.result,y.result);
 }
 assert.ok(changed>0);
});
test('returned vertices not aliased with prepared geometry, restored and reversed ordering',()=>{
 const S=make({...recipes.training[7],seed:6093351}).map(({f,plans})=>input(f,plans[0].normal[0])).find(x=>x&&solve(x,1).result.state==='witness');
 assert.ok(S);const token=prepareGeometry(S.feet),a=solve(S,1,false,token),expected=structuredClone(a);
 if(a.result.vertices.length)a.result.vertices[0][0]+=42;
 if(a.result.cop)a.result.cop[0]+=42;
 assert.deepEqual(solve(S,1,false,token),expected);assert.deepEqual(solve(structuredClone(S),1,false,token),expected);
});
test('registered recipe deterministic exact comparison and proxy improves',()=>{
 const row=recipes.training[0],base=evaluate({mode:0},row),cand=evaluate({mode:1},row);
 assert.ok(base.ok&&cand.ok&&cand.loss<1);assert.equal(base.baseSteps,cand.fullSteps);
 assert.deepEqual(evaluate({mode:1},row),cand);
});
