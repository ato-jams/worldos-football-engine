'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {scope,proposal,guard,solve,cases,evaluate}=require('./adapters/reduced-contact-impulse.cjs');
// Independent direct physical particles: representative contact particle
// mass mEff and rest mass M-mEff. This is an artificial realization of the
// diagonal translational effective inertia, NOT anatomical segment weights.
const S=(a,b)=>a.map((x,i)=>x+b[i]),D=(a,b)=>a.map((x,i)=>x-b[i]),K=(a,c)=>a.map(x=>x*c),L=a=>Math.hypot(...a);
const P=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],C=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const close=(a,b,t=1e-8)=>assert(L(D(a,b))<=t,JSON.stringify({a,b,t}));
function particle(f){
 const m=f.mEff,a=f.M-m,b=f.mb,off=K(f.n,-f.r);
 const rest=K(D(K(f.V,f.M),K(f.q,m)),1/a);
 const slip=D(S(f.vb,C(f.w,off)),f.q),vn=P(slip,f.n),base=vn<0?-(1+f.e)*vn*m*b/(m+b):0;
 // Oracle tangent impulse via bisection, not the implementation's quotient.
 const tang=D(slip,K(f.n,vn)),t=L(tang),direction=t>1e-15?K(tang,1/t):[0,0,0];
 let lo=0,hi=f.mu*base;
 function relativeAfter(J){return D(S(S(f.vb,K(J,1/b)),C(S(f.w,K(C(off,J),1/f.I)),off)),D(f.q,K(J,1/m)))}
 for(let i=0;i<65;i++){const mid=(lo+hi)/2,J=D(K(f.n,base),K(direction,mid));if(P(relativeAfter(J),direction)>0)lo=mid;else hi=mid}
 const J=D(K(f.n,base),K(direction,(hi+lo)/2)),q=D(f.q,K(J,1/m)),vb=S(f.vb,K(J,1/b)),w=S(f.w,K(C(off,J),1/f.I));
 const V=K(S(K(q,m),K(rest,a)),1/f.M);
 const E=(r,q,v,w)=>.5*(a*P(r,r)+m*P(q,q)+b*P(v,v)+f.I*P(w,w));
 const drift=(p,pre,post)=>S(S(p,K(pre,f.tau)),K(post,f.dt-f.tau));
 return {J,V,q,vb,w,p:drift(f.p,f.V,V),pq:drift(f.pq,f.q,q),pb:drift(f.pb,f.vb,vb),dE:E(rest,q,vb,w)-E(rest,f.q,f.vb,f.w),P0:S(S(K(rest,a),K(f.q,m)),K(f.vb,b)),P1:S(S(K(rest,a),K(q,m)),K(vb,b))};
}
const specs=[{family:0,seed:448110,count:800},{family:1,seed:5218394,count:800}];
test('independent direct-particle impulse, momentum, energy and substep drift',()=>{
 for(const spec of specs)for(const f of cases(spec)){
  if(!scope(f)){assert.equal(solve(f,1).state,'unknown');continue}
  const c=solve(f,1),r=particle(f);assert.equal(c.state,'witness');
  for(const k of ['J','V','q','vb','w','p','pq','pb'])close(c.output[k],r[k]);
  close(r.P0,r.P1);assert(r.dE<1e-8);assert(c.check.energyMismatch<1e-7);
  const old=solve(f,0);
  if(c.closing){assert.equal(old.state,'withheld');assert(old.check.momentum>1e-8)}
  else assert.equal(old.state,'witness');
 }
});
test('same physical guards reject omitted COM, double-counted recoil, end-time COM drift',()=>{
 let delayed=0;
 for(const f of cases({family:1,seed:3991,count:400}).filter(scope)){
  const good=proposal(f,1);if(L(good.J)<1e-8)continue;
  assert(!guard(f,proposal(f,0)).ok);
  assert(!guard(f,proposal(f,2)).ok);
  if(f.tau<f.dt-1e-5&&L(K(good.J,(f.dt-f.tau)/f.M))>1e-8){assert(!guard(f,proposal(f,3)).ok);delayed++}
 }
 assert(delayed>200);
});
test('rotation/reflection/Galilean drift and endpoint timing',()=>{
 const rot=a=>[-a[1],a[0],a[2]],reflect=a=>[-a[0],a[1],a[2]],axial=(a)=>K(reflect(a),-1);
 for(const f of cases({family:1,seed:87711,count:160}).filter(scope)){
  const o=solve(f,1).output;
  for(const [T,W] of [[rot,rot],[reflect,axial]]){
   let g={...f};for(let k of ['V','q','vb','n','p','pq','pb'])g[k]=T(f[k]);g.w=W(f.w);
   const q=solve(g,1);assert.equal(q.state,'witness');for(let k of ['J','V','q','vb','p','pq','pb'])close(q.output[k],T(o[k]));close(q.output.w,W(o.w));
  }
  const boost=[.33,-.71,.21],shift=[1.3,-.24,.7],g={...f,p:S(f.p,shift),pq:S(f.pq,shift),pb:S(f.pb,shift),V:S(f.V,boost),q:S(f.q,boost),vb:S(f.vb,boost)};
  const q=solve(g,1).output;close(q.J,o.J);for(let k of ['V','q','vb'])close(q[k],S(o[k],boost));for(let k of ['p','pq','pb'])close(q[k],S(S(o[k],shift),K(boost,f.dt)));
  for(const tau of [0,f.dt]){const q=solve({...f,tau},1).output;close(q.p,S(f.p,K(tau?f.V:q.V,f.dt)))}
 }
});
test('malformed or unsupported premises stay unknown; independent fixtures fixed; deterministic evaluate',()=>{
 const f=cases({family:1,seed:815,count:2})[1];
 for(const patch of [{externalImpulseKnownZero:false},{translationalModel:false},{M:1,mEff:2},{mEff:0},{mEff:NaN},{I:0},{tau:-.01},{n:[0,0,0]},{q:[NaN,0,0]}])assert.equal(solve({...f,...patch},1).state,'unknown');
 for(const spec of specs)for(const mode of [0,1]){const a=evaluate({mode},spec);assert.deepEqual(a,evaluate({mode},spec));assert(a.ok);assert.equal(a.loss,mode===0?1:0);assert(a.unknown>0);assert.equal(a.guardFailures,0)}
});
test('endpoint frozen yaw mobility: orthogonal-mode independent energy and torque oracle',()=>{
 let n=0;
 for(const fam of [0,1])for(const f of cases({family:fam,seed:89197+fam*127,count:900,yaw:true})){
  if(!scope(f)){assert.equal(solve(f,1).state,'unknown');continue}
  const c=solve(f,1),r=particle(f);assert.equal(c.state,'witness');n++;
  for(const k of ['J','V','q','vb','w','p','pq','pb'])close(c.output[k],r[k]);
  const a=[-f.yawArm[1],f.yawArm[0],0],a2=P(a,a),axis=a2>0?K(a,1/Math.sqrt(a2)):[1,0,0],k=1/f.mEff-1/f.M;
  // Diagonalize relative mobility into the yaw-arm direction and its
  // orthogonal subspace. Do not reuse the candidate inverse-matrix function.
  const pre=D(D(f.q,f.V),K(a,f.yawRate)),J=r.J,jp=P(J,axis),jo=D(J,K(axis,jp));
  const post=D(pre,S(K(axis,jp*(k-a2/f.yawI)),K(jo,k))),postYaw=f.yawRate-P(a,J)/f.yawI;
  const energy=(u,y)=>.5*(P(u,axis)**2/(k-a2/f.yawI)+P(D(u,K(axis,P(u,axis))),D(u,K(axis,P(u,axis))))/k+f.yawI*y*y);
  close(D(D(c.output.q,c.output.V),K(a,c.output.omega)),post);
  assert(Math.abs(c.output.omega-postYaw)<1e-10);assert(c.check.yawResidual<1e-8);
  const oldE=.5*f.M*P(f.V,f.V)+energy(pre,f.yawRate)+.5*(f.mb*P(f.vb,f.vb)+f.I*P(f.w,f.w));
  const newE=.5*f.M*P(r.V,r.V)+energy(post,postYaw)+.5*(f.mb*P(r.vb,r.vb)+f.I*P(r.w,r.w));
  assert(Math.abs(newE-oldE-r.dE)<1e-7);assert(newE-oldE<=1e-8);
  if(c.closing){assert.equal(solve(f,0).state,'withheld');assert(!guard(f,proposal(f,2)).ok)}
  // yaw+roll/pitch/support coupling and fractional-time yaw are not in scope.
  if(f.dt>0)assert.equal(solve({...f,tau:.5*f.dt},1).state,'unknown');
 }
 assert(n>1500);
});
