'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {scan,make,evaluate,geometry,normalInputs,impossible}=require('./adapters/normal-capture-existence.cjs');
const {training,holdout}=require('./fixtures/normal-capture-existence-recipes.cjs');
const simple={feet:[[[-.16,-.06],[-.08,-.06],[-.08,.06],[-.16,.06]],[[.08,-.06],[.16,-.06],[.16,.06],[.08,.06]]],p:[0,0],v:[0,0],drag:[0,0],request:[0,0],z:.9,zv:0,dz:0,m:60,g:10,dt:.005,mu:.6,actuator:500,share:.5,shareRate:2,margin:.001,zLo:.35,zHi:.901,vzCap:.2,loadCaps:[450,450],normals:[600,480,720,360,840,0]};
function parity(f){
 const a=scan(f,0),b=scan(f,1);assert.deepStrictEqual(a.results,b.results);assert.deepStrictEqual(a.selected,b.selected);assert.equal(a.w.guardErrors+b.w.guardErrors,0);return b;
}
test('finite normal candidates integrated vertical force; exact order-preserved witness',()=>{
 const f=structuredClone(simple),copy=structuredClone(f),a=parity(f);
 assert.equal(a.selected.N,600);assert.equal(a.selected.index,0);assert.equal(a.selected.nextHeight,.9);assert.deepStrictEqual(a.selected.force,[0,0]);assert.deepStrictEqual(f,copy);
 const b=parity({...simple,zHi:.900001,loadCaps:[300,300]});assert.equal(b.selected.N,600);assert.ok(b.w.blockedVertical>0&&b.w.blockedLoad===0);
 const c=parity({...simple,loadCaps:[100,100]});assert.equal(c.selected,null);assert.ok(c.w.blockedLoad>0);
});
test('changing normal force can change one-step existence: do not stop after blocked preferred N',()=>{
 const f=make(training[28])[4],r=parity(f);
 assert.equal(r.selected.index,5);assert.ok(r.w.faceReject>0);
 assert.equal(r.results[0],null);assert.ok(r.selected.N!==f.normals[0]);
});
test('capture and pressure/force disjoint proof vs exact solver and near-zero margin',()=>{
 const outer=parity({...simple,v:[.9,.9]});assert.ok(outer.w.faceReject>0);assert.equal(outer.selected,null);
 const force=parity({...simple,p:[.14,0],actuator:0});assert.ok(force.w.forceReject>0);
 for(let i=-30;i<=30;i++){const f={...simple,v:[0,(.06-simple.margin)/(simple.dt+Math.sqrt(simple.z/simple.g))+i*1e-6]};parity(f);}
 const e=geometry(simple)[0],n=normalInputs(simple,600);assert.ok(e&&n);
 const p={...simple,p:[0,.059],v:[0,0],actuator:0,shareRate:0};
 assert.equal(impossible(p,normalInputs(p,600),geometry(p),{faceChecks:0}),null);
});
test('mirrored and translated actual states retain comparisons without forced success',()=>{
 const mirror=([x,y])=>[-x,y],shift=([x,y])=>[4+x,-3+y];
 const f={...simple,p:[.01,-.01],v:[.08,-.03],request:[.3,.2]};
 const a=parity(f),b=parity({...f,p:shift(mirror(f.p)),v:mirror(f.v),request:mirror(f.request),drag:mirror(f.drag),feet:f.feet.map(P=>P.map(p=>shift(mirror(p))))});
 assert.equal(a.selected.N,b.selected.N);
 assert.ok(a.selected.force.every((x,i)=>Math.abs(mirror(a.selected.force)[i]-b.selected.force[i])<1e-7));
});

test('independent fixed recipe families preserve all finite-normal decisions and reduce work',()=>{
 for(const rec of [training[1],training[15],training[29],holdout[0],holdout[12],holdout[23]]){
  const a=evaluate({mode:0},rec),b=evaluate({mode:1},rec);assert.ok(a.ok&&b.ok);assert.ok(b.loss<a.loss);assert.equal(a.witnesses,b.witnesses);assert.equal(a.exists,b.exists);
 }
});
test('invalid, unsupported and malformed states decline rather than claiming viability',()=>{
 for(const f of [{...simple,z:0},{...simple,dt:1},{...simple,p:[Infinity,0]},{...simple,loadCaps:[0,0]},{...simple,feet:[simple.feet[0],[[0,0],[0,0],[0,0]]]}])assert.equal(parity(f).selected,null);
 const records=[training[4],holdout[12],training[18]];assert.deepStrictEqual(records.map(f=>evaluate({mode:1},f)),records.slice().reverse().map(f=>evaluate({mode:1},f)).reverse());
});
