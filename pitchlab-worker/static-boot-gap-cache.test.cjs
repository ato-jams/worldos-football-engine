'use strict';
const assert=require('node:assert/strict'),test=require('node:test'),A=require('./adapters/static-boot-gap-cache.cjs'),task=require('./fixtures/static-boot-gap-cache.json');
function foot(){return {origin:[0,0,0],yaw:0,pitch:0,scale:1,lo:[-.1,-.05,0],hi:[.1,.05,.1],radius:.1,pad:.03,rev:1,cacheable:true};}
test('clipping guards against discontinuous expanded-box fallback at a corner',()=>{
 const f=foot(),q=[.1+.13-1e-7,.05+.13-1e-7,.05],out=[q[0]+2e-7,q[1],q[2]],cache={},w=A.work();
 const a=A.check(f,q,.04,cache,1,w);assert.equal(a.state,'clear');assert.ok(a.lower>.04);
 const b=A.check(f,out,.04,cache,1,w);assert.equal(b.state,'unknown');assert.equal(b.mode,'direct');assert.equal(b.lower,f.pad);
 assert.equal(w.boundFailed,1);assert.equal(w.queries,2);
});
test('cache can use same exact gap but must evaluate current tube and invalidate changed values, including in-place mutation',()=>{
 const f=foot(),p=[.23,0,.05],cache={},w=A.work();
 assert.equal(A.check(f,p,0,cache,1,w).state,'clear');
 assert.equal(A.check(f,p,.035,cache,1,w).state,'unknown');assert.equal(w.exactReuse,1);
 f.origin[0]=.05;assert.equal(A.check(f,p,0,cache,1,w).state,'unknown');
 f.radius=.05;const b=A.check(f,p,0,cache,1,w),a=A.check(f,p,0,{},0,A.work());
 assert.equal(a.state,b.state);assert.equal(b.mode,'direct');
 f.hi[0]+=.01;assert.equal(A.check(f,p,0,cache,1,w).mode,'direct');
 f.cacheable=false;assert.equal(A.check(f,p,0,cache,1,w).mode,'direct');
 f.cacheable=true;assert.equal(A.check(f,p,0,cache,1,w).mode,'direct');
 assert.equal(A.check(f,p,-1,cache,1,w).state,'unknown');assert.equal(cache.entry,null);
});
test('strict cutoff, enclosed boundary scope, and box fallback preserve baseline classification',()=>{
 const f=foot(),p=[.2,0,.05],cache={},w=A.work();
 assert.equal(A.check(f,p,0,cache,1,w).state,'unknown');
 const inside=[0,0,.05];assert.equal(A.check(f,inside,0,cache,1,w).state,'unknown');
 const f2={...f,radius:.01};assert.equal(A.check(f2,inside,0,cache,1,w).state,'clear'); // boundary, NOT solid overlap.
 assert.equal(A.check(f2,[0,0,.05],-.1,cache,1,w).state,'unknown');
 assert.equal(A.check({...f2,pitch:Math.PI},p,0,cache,1,w).state,'unknown');
});
test('independent analytic boundary oracle: rigid transform parity, no false clear/reject, no per-case reference query increase',()=>{
 for(const nm of ['training','holdout']){
  let bq=0,cq=0,btri=0,ctri=0,exact=0,reuse=0,invalid=0;
  for(const f of task[nm]){
   const b=A.evaluate({mode:0},f),c=A.evaluate({mode:1},f);
   assert.ok(b.ok&&c.ok,JSON.stringify({f,b,c}));assert.deepEqual(c,A.evaluate({mode:1},f));
   assert.equal(c.falseClear+c.falseReject+c.oracleMismatch+c.boundAboveOracle,0);
   assert.ok(c.trialWork.queries<=b.trialWork.queries);assert.deepEqual(b.counts,c.counts);
   bq+=b.trialWork.queries;cq+=c.trialWork.queries;btri+=b.trialWork.triangles;ctri+=c.trialWork.triangles;exact+=c.trialWork.exactReuse;reuse+=c.trialWork.boundReuse;invalid+=c.trialWork.invalid;
  }
  assert.ok(cq<bq*.7&&ctri<btri&&reuse>0&&exact>0&&invalid>0);
 }
 assert.equal(new Set([...task.training,...task.holdout].map(x=>x.seed)).size,168);
});
