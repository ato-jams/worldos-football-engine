'use strict';
const assert=require('node:assert/strict'),test=require('node:test');
const A=require('./adapters/dynamic-support-terminal-envelope.cjs');
const F=require('./fixtures/dynamic-support-terminal-envelope.cjs');
const tri=(x,y)=>[[x-.02,y-.02],[x+.02,y-.02],[x,y+.02]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
test('directional min/max equal exhaustive finite controls at all corners; independent direct vector integration',()=>{
 const row={p:[.01,-.02],v:[.09,-.11],steps:[
  {parts:[tri(-.08,.01),tri(.08,-.02)],lo:0,hi:1,dt:.01,lambda:11,dragBound:.03},
  {parts:[tri(-.08,.01),tri(.08,-.02)],lo:0,hi:0,dt:.008,lambda:14,dragBound:.04},
  {parts:[tri(.29,-.05),tri(.08,-.02)],lo:.06,hi:.25,dt:.006,lambda:9,dragBound:.02}
 ],target:tri(.29,-.05).concat(tri(.08,-.02)),tau:.31,margin:.001};
 for(const {n} of A.faces(row.target)){
  let controls=0,mins=[Infinity,Infinity],maxs=[-Infinity,-Infinity];
  function traverse(i,p,v){
   if(i===row.steps.length){controls++;const vals=[dot(p,n),dot(p.map((x,j)=>x+row.tau*v[j]),n)];vals.forEach((x,k)=>{mins[k]=Math.min(mins[k],x);maxs[k]=Math.max(maxs[k],x)});return}
   const s=row.steps[i];
   // Discrete vertices, both endpoints of each allowed share, and both
   // extremes of the n-directed drag projection: all scalar extrema.
   for(const a of s.parts[0])for(const b of s.parts[1])for(const w of new Set([s.lo,s.hi]))for(const sign of [-1,1]){
    const u=a.map((x,j)=>w*x+(1-w)*b[j]),acc=p.map((x,j)=>s.lambda*(x-u[j])+sign*n[j]*s.dragBound);
    traverse(i+1,p.map((x,j)=>x+v[j]*s.dt+.5*acc[j]*s.dt*s.dt),v.map((x,j)=>x+acc[j]*s.dt));
   }
  }
  traverse(0,row.p,row.v);assert.ok(controls>20000);
  for(const mode of [0,1]){
   const b=A.directional(row,n,mode,A.count()),oracle=[mins[0],maxs[0],mins[1],maxs[1]];
   b.forEach((x,k)=>assert.ok(Math.abs(x-oracle[k])<1e-12));
  }
 }
});
test('a dynamic terminal need not lie in the previous instantaneous support hull',()=>{
 const hold=tri(0,0),future=tri(.20,0),old=tri(-.15,0);
 const row={p:[0,0],v:[.47,0],tau:.30,margin:0,steps:[{parts:[old,hold],lo:0,hi:0,dt:.01,lambda:12,dragBound:0},{parts:[future,hold],lo:0,hi:0,dt:.01,lambda:12,dragBound:0}],target:hold.concat(future)};
 const q=A.run(row,1);assert.equal(q.state,'not-rejected');
 const staticTarget={...row,target:hold};assert.equal(A.run(staticTarget,1).state,'reject-necessary');
 // This asserts only the alternative terminal necessary bound, not that
 // such a step has full body/force feasibility.
});
test('unsupported schedule is unknown rather than success or proof of rejection',()=>{
 const r=A.make(F.training[0]).at(-1);
 for(const mode of [0,1])assert.equal(A.run(r,mode).state,'unknown');
 for(const mode of [0,1])assert.equal(A.run({...A.make(F.training[0])[0],steps:[]},mode).state,'unknown');
});
test('registered boundary parity, invalid controls, sample trajectory containment and operation proxy',()=>{
 for(const f of [F.training[0],F.training[7],F.holdout[0],F.holdout[9]]){
  const a=A.evaluate({mode:0},f),b=A.evaluate({mode:1},f);
  assert.ok(a.ok&&b.ok);assert.equal(a.rejects,b.rejects);assert.equal(a.samplePassing,b.samplePassing);
  assert.ok(b.samplePassing>0&&b.rejects>0&&b.unsupported>0);assert.ok(b.fallback>0&&b.loss<.45);
  assert.deepEqual(A.evaluate({mode:1},f),b);
 }
});
