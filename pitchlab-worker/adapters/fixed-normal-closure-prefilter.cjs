'use strict';
// Standalone artificial fixed-Jn impulse admission benchmark.
// The bounds below reject only; they never accept an interval, prove a
// feasible human motion, replace a gap residual, or modify ball state.
const A=require('./fixed-normal-floor-impulse.cjs');
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),norm=a=>Math.hypot(...a);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const rng=seed=>{let s=seed>>>0;return()=>((s=Math.imul(s,1664525)+1013904223>>>0)/4294967296)};
const TOL=1e-9,ROUND=1e-11;
function parameters(x){
 const p=A.parameters(x),nz=x.n[2],k=1/x.c.m+1/x.mass;
 return {...p,nz,k,vn:dot(p.pre,x.n),ground:x.ground};
}
function bounds(p){
 const {m,jn,nz,cap,vz,k,vn,kt,a,ground}=p;
 // Every admissible tangential impulse has |Jtz| <= cap sqrt(1-nz²).
 // With frictionless active floor complementarity:
 // G=max(0,-m*vz-jn*nz-Jtz). Otherwise G=0.
 const reach=cap*Math.sqrt(Math.max(0,1-nz*nz));
 const minG=ground?Math.max(0,-m*vz-jn*nz-reach):0;
 const maxG=ground?Math.max(0,-m*vz-jn*nz+reach):0;
 const vUpper=vn+k*jn+nz*(nz>=0?maxG:minG)/m;
 // Independent relaxation of tangential and floor work. Separate
 // minimizers need not coincide; adding minima is a valid lower bound.
 const aLen=norm(a),slip=Math.min(cap,aLen/kt);
 const eLower=vn*jn+.5*k*jn*jn-aLen*slip+.5*kt*slip*slip-(ground?.5*maxG*maxG/m:0);
 return {minG,maxG,vUpper,eLower};
}
function actual(x,q){
 const r=x.r,n=x.n,J=q.J,G=q.G,m=x.c.m,I=x.c.I,M=x.mass;
 const impulse=J.map((v,i)=>v+(i===2?G:0)),newV=x.ball.v.map((v,i)=>v+impulse[i]/m),spin=cross(r,J);
 const newW=x.ball.w.map((v,i)=>v+spin[i]/I),newBody=x.bodyV.map((v,i)=>v-J[i]/M);
 const spinV=cross(newW,r);
 const vn=dot(newV.map((v,i)=>v+spinV[i]-newBody[i]),n);
 const energy=.5*(m*(dot(newV,newV)-dot(x.ball.v,x.ball.v))+I*(dot(newW,newW)-dot(x.ball.w,x.ball.w))+M*(dot(newBody,newBody)-dot(x.bodyV,x.bodyV)));
 const tangent=J.map((v,i)=>v-dot(J,n)*n[i]);
 const ok=vn>=-TOL&&energy<=TOL&&(!x.ground||newV[2]>=-TOL)&&Math.abs(dot(J,n)-x.jn)<=TOL&&norm(tangent)<=x.mu*x.jn+TOL&&G>=0&&(!x.ground||Math.abs(G*newV[2])<=TOL);
 return {ok,vn,energy,G,J,newV,newW,newBody};
}
function cases(f){
 const random=rng(f.seed),rows=[];
 for(let i=0;i<f.count;i++){
  const family=f.family||0,regime=i%(family?4:7)===0?'free-space':'resting-floor',nz=i%17===0?-1:i%19===0?1:i%23===0?0:family?Math.sin((random()-.5)*Math.PI):2*random()-1;
  const closing=.0001+.0198*random(),mass=(family?.45:.7)+(family?9:5)*random(),mu=i%13===0?0:(family?1.1:.85)*random(),slip=i%4===0?0:(family?.16:.08)*random();
  const ratio=(family?[0,.173,.47,.85,.99999,1.00001,1.48,2.7,5.1,11.7]:[0,.08,.4,.8,.99,1,1.3,2,4,10])[i%10];
  const jn=closing/(1/.43+1/mass)*ratio;
  const vz=regime==='resting-floor'?(random()-.5)*1e-6:0;
  rows.push({seed:Math.floor(random()*2**32),regime,nz,az:6.283185307*random(),closing,mass,mu,slip,jn,vz});
 }
 return rows;
}
function evaluate(profile,f){
 if(![0,1,2].includes(profile.mode))throw Error('bad mode');
 let rejects=0,normal=0,energy=0,falseReject=0,falseAccept=0,unsafeBounds=0,priorMismatch=0,admitted=0,rootCalls=0,boundsCalls=0,boundaries=0;
 for(const fixture of cases(f)){
  const x=A.setup(fixture),p=parameters(x),b=bounds(p),oracle=actual(x,A.reference(x));
  if(oracle.vn>b.vUpper+ROUND||oracle.energy<b.eLower-ROUND||oracle.G<b.minG-ROUND||oracle.G>b.maxG+ROUND)unsafeBounds++;
  if(oracle.ok)admitted++;
  if(Math.abs(oracle.vn+TOL)<ROUND||Math.abs(oracle.energy-TOL)<ROUND)boundaries++;
  const normalFail=b.vUpper < -TOL-ROUND,energyFail=b.eLower>TOL+ROUND;
  if(profile.mode)boundsCalls++;
  let now;
  if(profile.mode&&(normalFail||(profile.mode===2&&energyFail))){
   rejects++;if(normalFail)normal++;else energy++;now=false;
  }else{
   const prior=A.solve(x,1);rootCalls+=prior.calls;now=actual(x,prior).ok;
   if(now!==oracle.ok)priorMismatch++;
  }
  if(now&&!oracle.ok)falseAccept++;if(!now&&oracle.ok)falseReject++;
 }
 // Explicit arithmetic proxy: one vector/root evaluation weighted 8 and
 // scalar/disk bound evaluation weighted 1. Independent exact reference
 // work is evidence-only and excluded equally from both profiles.
 const loss=(8*rootCalls+boundsCalls)/f.count;
 return {ok:!unsafeBounds&&!falseAccept&&!falseReject&&!priorMismatch,loss,rootCalls,boundsCalls,rejects,normal,energy,falseReject,falseAccept,unsafeBounds,priorMismatch,admitted,boundaries,cases:f.count};
}
module.exports={evaluate,cases,parameters,bounds,actual};
