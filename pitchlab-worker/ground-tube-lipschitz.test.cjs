'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),A=require('./adapters/ground-tube-lipschitz.cjs');
const fixture=(i,j)=>A.fixture({seed:486327+Math.imul(i,174581),family:i%2},j);
test('independent rotated world orthogonal projection vs inverse-frame solid distance',()=>{
 for(let i=0;i<40;i++)for(let j=0;j<32;j++){
  const f=fixture(i,j);
  for(const u of [0,.071,.5,.93,1]){const p=A.pose(f.a,f.b,u);
   assert(Math.abs(A.distance(f.sh,p,f.ball.p)-A.independentDistance(f.sh,p,f.ball.p))<1e-10);}
 }
});
test('ground tube displacement of every trapezoidal substep, unsupported states remain unknown',()=>{
 let count=0;
 for(let i=0;i<48;i++)for(let j=0;j<32;j++){const f=fixture(i,j),r=A.reach(f.ball,f.c);
  if(r!==null){for(const x of f.preview){assert(Math.hypot(...x.p.map((p,i)=>p-f.ball.p[i]))<=r.radius+1e-10);count++;}}
  if(A.domain(f)===null)for(let m=0;m<3;m++){const w=A.work();assert.equal(A.classify(f,m,w),'unknown');assert.equal(w.samples,0);}
 }
 assert(count>1000);
});
test('sufficient material-point displacement bounds on independent rotating vertices including pivot crossing',()=>{
 for(let i=0;i<30;i++)for(let j=0;j<32;j++){
  const f=fixture(i,j);if(A.domain(f)===null)continue;
  for(let k=0;k<8;k++){const x=f.sh.lo.map((l,i)=>(k>>i&1)?f.sh.hi[i]:l);
   for(let u=0;u<1;u+=.125){const v=Math.min(1,u+.125),p=A.world(f.sh,A.pose(f.a,f.b,u),x),q=A.world(f.sh,A.pose(f.a,f.b,v),x);
    const d=Math.hypot(...q.map((b,i)=>b-p[i]));
    for(let m=0;m<3;m++)assert(d<=A.displacement(f,m,u,v,A.work())+1e-10);
   }
  }
 }
});
test('clear never loses baseline certificate or contradicts independent worst tube sampled clearance',()=>{
 let extra=0,clear=0;for(let i=0;i<96;i++){
  const rec={seed:8251469+i*13603,family:i%2};
  for(let m=0;m<3;m++){const x=A.evaluate({mode:m},rec);assert(x.ok);assert.equal(x.falseClear,0);assert.equal(x.lostBaselineClear,0);assert(x.loss<=1.01);extra+=x.additionalClear;clear+=x.rows.filter(x=>x.b==='clear').length;}
 }
 assert(extra>0);assert(clear>1000);
});
