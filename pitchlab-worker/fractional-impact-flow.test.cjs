'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),A=require('./adapters/fractional-impact-flow.cjs');
function fixture(){return A.fixtures({seed:3214,family:1,count:1})[0]}
const clone=structuredClone,err=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]));
test('independent analytic root, phase flow and point reaction closure: all refinements',()=>{
 for(const family of [0,1])for(const f of A.fixtures({seed:family?881455:19072,family,count:80})){
  const o=A.oracle(f);if(!o){assert(!A.admission(f,A.propose(f,1),o).ok);continue}
  const input=JSON.stringify(f);
  for(const n of [1,2,4,8]){
   const p=A.propose(f,1,n),v=A.admission(f,p,o);assert(v.ok,JSON.stringify(v));
   assert(v.momentum<1e-9);assert(v.yaw<1e-9);assert(v.rootGap<1e-10);assert(v.time<1e-12);assert(p.end.t-f.start.t>0);
   assert(!A.admission(f,A.propose(f,0,n),o).ok);
  }
  assert.equal(JSON.stringify(f),input);
 }
});
test('20 event, PVA, ordering, closure and timing mutants rejected',()=>{
 const f=fixture(),p=A.propose(f,1,2);assert(A.admission(f,p).ok);
 const mutators=[
  x=>x.fraction+=.001,x=>x.event.fraction+=.001,x=>x.event.time+=.001,x=>x.event.normal[0]+=.001,x=>x.event.point[0]+=.001,
  x=>x.event.arm[0]+=.001,x=>x.event.J[0]+=.001,x=>x.event.pre.p[0]+=.001,x=>x.event.post.yaw+=.001,x=>x.event.seed.p[0]+=.001,
  x=>x.event.seed.v[0]+=.001,x=>x.event.seed.a[0]+=.001,x=>x.flow.reverse(),x=>x.flow.pop(),x=>x.flow[0].h+=.001,
  x=>x.flow[0].acceleration.body[0]+=.001,x=>x.flow[2].before.v[0]+=.001,x=>x.flow[2].after.vb[0]+=.001,x=>x.end.pb[0]+=.001,x=>x.end.t+=.001,
 ];
 for(const mutate of mutators){const q=clone(p);mutate(q);assert(!A.admission(f,q).ok)}
});
test('unknown support reaction / unsupported order / initial overlap / missing nonfinite',()=>{
 const f=fixture(),mods=[f=>f.instantSupportImpulseKnownZero=false,f=>f.singleEvent=false,f=>f.fixedNormal=false,f=>f.start.pb=clone(f.start.q),f=>f.M=NaN,f=>f.Iyaw=.00001,f=>f.start.v=null];
 for(const m of mods){const q=clone(f);m(q);assert.equal(A.oracle(q),null);assert(!A.admission(q,A.propose(q,1)).ok)}
});
test('proper planar rotation, translation and horizontal boost',()=>{
 const f=fixture(),o=A.propose(f,1,8),a=.83,c=Math.cos(a),s=Math.sin(a),R=p=>[c*p[0]-s*p[1],s*p[0]+c*p[1],p[2]],shift=[.4,-.8,.1],boost=[.3,-.2,0],plus=(v,w)=>v.map((x,i)=>x+w[i]);
 const q=clone(f);q.n=R(q.n);
 for(const k of ['p','pb','q'])q.start[k]=plus(R(q.start[k]),shift);
 for(const k of ['v','vb','vq'])q.start[k]=plus(R(q.start[k]),boost);
 q.start.w=R(q.start.w);q.start.heading+=a;
 for(const phase of ['pre','post'])for(const k of ['body','ball','point'])q[phase][k]=R(q[phase][k]);
 const p=A.propose(q,1,8);assert(A.admission(q,p).ok);assert(Math.abs(o.fraction-p.fraction)<1e-10);
 assert(err(R(o.event.J),p.event.J)<1e-10);assert(err(plus(plus(R(o.end.p),shift),boost.map(x=>x*f.dt)),p.end.p)<1e-10);
 assert(err(plus(R(o.end.v),boost),p.end.v)<1e-10);
});
test('same synthetic matrix, admission baseline versus actual-time split',()=>{
 const spec={seed:217741,count:160,family:1},b=A.evaluate({mode:0},spec),c=A.evaluate({mode:1},spec);
 assert(b.ok&&c.ok);assert(b.opportunities===c.opportunities&&b.unknown===c.unknown);
 assert(b.loss===1&&c.loss===0&&c.accepted===4*c.opportunities&&c.invalidAdmitted===0);
});
