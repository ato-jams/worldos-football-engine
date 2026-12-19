'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/contact-normal-frontier.cjs');
const task=require('./fixtures/contact-normal-frontier.cjs');
const fixture=task.training[0],baseline=task.baseline,mid={times:17,normals:9,recoveries:5};
const add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]),mul=(a,k)=>a.map(v=>v*k);
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1],norm=v=>Math.hypot(...v),unit=v=>mul(v,1/norm(v));
const rot=(p,a)=>[p[0]*Math.cos(a)-p[1]*Math.sin(a),p[0]*Math.sin(a)+p[1]*Math.cos(a)];
const close=(a,b,e=1e-8)=>assert.ok(Math.abs(a-b)<=e,`${a} != ${b}`);
const closeVec=(a,b,e=1e-8)=>assert.ok(norm(sub(a,b))<=e,`${a} != ${b}`);
function bezier(b,u) {
 let row=b.map(p=>p.slice());
 while(row.length>1)row=row.slice(1).map((p,i)=>add(mul(row[i],1-u),mul(p,u)));
 return row[0];
}
function diskRadius(d,axes,yaw=0) {
 const p=rot(d,-yaw);
 return Math.sqrt((axes[0]*p[0])**2+(axes[1]*p[1])**2);
}
function supportGap(d,f) {
 const gap=n=>dot(d,n)-diskRadius(n,f.axes)-diskRadius(n,f.otherAxes,f.otherYaw);
 // Independent discrete direction check, refined only for near-touching.
 let best=norm(d)>1e-10?gap(unit(d)):-Infinity;
 if(best>=-1e-8)return best;
 for(let k=0;k<720;k++)best=Math.max(best,gap([Math.cos(k*Math.PI/360),Math.sin(k*Math.PI/360)]));
 return best;
}
function auditPhase(f,phase,T,at,ball0,vel) {
 const points=phase.b, dv=A.deriv(points,T),da=A.deriv(dv,T),dj=A.deriv(da,T);
 // Dense audit supplements the continuous certificate; it does not replace it.
 for(let k=0;k<=Math.max(200,Math.ceil(T*960));k++){
  const u=k/Math.max(200,Math.ceil(T*960)),t=u*T,p=bezier(points,u);
  const b=add(ball0,mul(vel,t)),other=add(f.other,mul(f.otherV,at+t));
  const near=A.closestEllipse(sub(b,p),f.axes);
  assert.ok(near.outside&&near.dist>=f.r-2e-7,'ball overlap');
  assert.ok(supportGap(sub(other,p),f)>=-2e-5,'support collision sample');
  const bOther=A.closestEllipse(rot(sub(b,other),-f.otherYaw),f.otherAxes);
  assert.ok(bOther.outside&&bOther.dist>=f.r-2e-7,'other-ball overlap');
  assert.ok(norm(sub(p,mul(f.hipV,at+t)))<=f.reach+1e-8,'reach sample');
  assert.ok(norm(bezier(dv,u))<=f.speed+1e-8,'speed sample');
  assert.ok(norm(bezier(da,u))<=f.accel+1e-8,'accel sample');
  assert.ok(norm(bezier(dj,u))<=f.jerk+1e-8,'jerk sample');
 }
}
test('queue frozen holdout, 24 distinct controlled profiles, invalid and no impulse classifications',()=>{
 assert.equal(task.training.length,32);assert.equal(task.holdout.length,16);
 assert.equal(require('node:crypto').createHash('sha256').update(JSON.stringify(task.holdout)).digest('hex'),'032a77483a8472e5eefa749686c3c89189c4335734d8c7831f45aec52dd17296');
 assert.equal(task.candidates.length,24);assert.equal(new Set(task.candidates.map(JSON.stringify)).size,24);
 assert.equal(A.evaluate(mid,{...fixture,mu:-1}).ok,false);
 assert.equal(A.evaluate(mid,{...fixture,goal:fixture.ballV}).kind,'no-impulse-requested');
 assert.equal(A.evaluate(mid,{...fixture,goal:fixture.ballV}).feasible,false);
 // Previously falsely certified when the other shoe initially overlapped
 // the freely translating ball and then moved away.
 const otherOverlap={...fixture,other:fixture.ball.slice(),otherV:[3,0]};
 assert.equal(A.evaluate(baseline,otherOverlap).feasible,false);
 assert.equal(A.evaluate(mid,otherOverlap).feasible,false);
 const crossing=A.normalizeFixture({...fixture,other:[.39,-.4],otherV:[0,1]});
 const phase=A.certificate(crossing,{p0:[-.55,.15],v0:[0,0],p1:[-.55,.15],v1:[0,0],T:.7,at:0,ball0:[.39,0],ballV:[0,0],n:null});
 assert.equal(phase.ok,false);assert.match(phase.reason,/other-ball/);
 for(const id of ['initial-ball-overlap','support-cross-forbidden','unreachable-target','reach-oblique-infeasible']){
  const r=A.evaluate(mid,task.training.find(f=>f.id===id));assert.equal(r.feasible,false,id);assert.equal(r.ok,true,id);
 }
 const zero=task.training.find(f=>f.id==='zero-cone');
 assert.deepEqual(A.evaluate(mid,zero),A.evaluate({...mid,normals:1},zero));
});
test('independent contact normal/force checks at cone boundary, moving/rotating ball; no gap, overlap or receding impulses',()=>{
 for(const mu of [0,.2,.75]){
  const f=A.normalizeFixture({...fixture,ballV:[.3,-.15],goal:[.93,.41],spin:-13,mu});
  const n0=unit(sub(f.goal,f.ballV));
  for(const theta of [-Math.atan(mu),0,Math.atan(mu)]){
   const inv=A.inverseContact(f,rot(n0,theta),f.ball),hit=A.forwardContact(f,f.ball,inv.center,inv.U);
   assert.ok(hit.ok);closeVec(hit.ballV,f.goal);assert.ok(Math.abs(hit.jt)<=mu*hit.jn+1e-8);
   for(const k of ['momentum','angular','totalAngular','restitution','friction','slipError'])assert.ok(hit[k]<2e-7,k);
   assert.ok(hit.energyDelta<=0);
   assert.equal(A.forwardContact(f,f.ball,sub(inv.center,mul(inv.n,.001)),inv.U),null);
   assert.equal(A.forwardContact(f,f.ball,add(inv.center,mul(inv.n,.001)),inv.U),null);
   assert.equal(A.forwardContact(f,f.ball,inv.center,sub(f.ballV,mul(inv.n,1))),null);
  }
 }
});
test('oblique reachable contact locus permits contact+recovery unavailable on aligned normal',()=>{
 const raw=task.training.find(f=>f.id==='reach-oblique-normal-witness'), f=A.normalizeFixture(raw);
 assert.equal(A.evaluate(baseline,raw).feasible,false);
 assert.equal(A.evaluate({...mid,normals:1},raw).feasible,false);
 const r=A.search(mid,raw);assert.ok(r.best);const b=r.best;
 assert.ok(Math.abs(b.theta)>.1);assert.ok(b.hit.ok);
 const ballAt=add(f.ball,mul(f.ballV,b.T));
 auditPhase(f,b.pre,b.T,0,f.ball,f.ballV);
 auditPhase(f,b.post,b.R,b.T,ballAt,b.hit.ballV);
 closeVec(b.post.b[0],b.center);closeVec(b.post.b.at(-1),b.landing);
 closeVec(A.deriv(b.pre.b,b.T).at(-1),b.U);
 closeVec(A.deriv(b.post.b,b.R)[0],b.hit.Uout);
 closeVec(A.deriv(b.post.b,b.R).at(-1),b.landingV);
});
test('representative frozen fixtures: deterministic contact/recovery, dense guard and individual nonregression',()=>{
 const cases=[...task.training,...task.holdout];
 for(const raw of cases){
  const b=A.evaluate(baseline,raw),r=A.evaluate(mid,raw);
  assert.ok(b.ok&&r.ok,raw.id);assert.ok(r.loss<=b.loss+1e-7,raw.id);
  assert.deepEqual(r,A.evaluate(mid,structuredClone(raw)),raw.id);
  if(r.feasible){
   assert.ok(r.targetError<=.02&&r.preResidual<2e-7&&r.endpointResidual<2e-7&&r.hit.ok);
   // Audit four distinct motion contexts (dense samples independent of hull).
   if(['moving-forward','left-redirection','held-moving-hip','held-small-dv'].includes(raw.id)){
    const f=A.normalizeFixture(raw),m=A.search(mid,raw).best;
    auditPhase(f,m.pre,m.T,0,f.ball,f.ballV);auditPhase(f,m.post,m.R,m.T,add(f.ball,mul(f.ballV,m.T)),m.hit.ballV);
   }
  }
 }
});
test('SE(2) and reflection transform the same contact/recovery outcome without labels',()=>{
 const f=task.training.find(f=>f.id==='reach-oblique-normal-witness'), angle=.777, offset=[1.21,-.83];
 const rigid={...f,yaw:f.yaw+angle,otherYaw:f.otherYaw+angle,id:'unused label'};
 for(const k of ['hip','shoe','landing','ball','other'])rigid[k]=add(rot(f[k],angle),offset);
 for(const k of ['hipV','shoeV','landingV','ballV','goal','otherV'])rigid[k]=rot(f[k],angle);
 const mirror={...f,yaw:-f.yaw,otherYaw:-f.otherYaw,spin:-f.spin,id:'another label'};
 for(const k of ['hip','shoe','landing','ball','other','hipV','shoeV','landingV','ballV','goal','otherV'])mirror[k]=[f[k][0],-f[k][1]];
 const a=A.evaluate(mid,f),b=A.evaluate(mid,rigid),c=A.evaluate(mid,mirror);
 assert.ok(a.feasible&&b.feasible&&c.feasible);
 for(const v of [b,c]){close(a.loss,v.loss);close(a.T,v.T);close(a.R,v.R)}
 close(a.theta,b.theta);close(a.theta,-c.theta);
 closeVec(a.center,b.center);closeVec(a.U,b.U);closeVec(a.center,[c.center[0],-c.center[1]]);
 closeVec(a.U,[c.U[0],-c.U[1]]);close(a.hit.spin,-c.hit.spin);
});
