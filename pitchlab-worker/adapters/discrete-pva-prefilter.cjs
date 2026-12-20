'use strict';
// Independent, artificial polynomial point paths and rotating cuboids.
// The sample guard is discrete, not continuous-time human feasibility.
const add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]);
const mul=(a,k)=>a.map(v=>v*k),dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
const norm=a=>Math.hypot(...a);
const zero=[0,0,0],z=[0,0,1];
const cap=350;
const validVec=x=>Array.isArray(x)&&x.length===3&&x.every(Number.isFinite);
function basis(u,T){
 const s=u*u,c=s*u,d=c*u,e=d*u;
 return [10*c-15*d+6*e,T*(u-6*c+8*d-3*e),T*(-4*c+7*d-3*e),
   64*c*(1-u)**3,.5*T*T*s*(1-u)**3];
}
function weights(p){return [sub(p.end,p.start),p.v0,p.v1,mul(z,p.lift),mul(p.normal,p.retreat)];}
function sum(w,b){let q=[0,0,0];for(let i=0;i<w.length;i++)q=add(q,mul(w[i],b[i]));return q;}
function position(p,j){
 // Independent absolute-position reference; no cached finite differences.
 const t=j/p.n,T=p.n*p.dt,u=t*t;
 const h=t*u*(10+t*(-15+6*t)),h0=t+t*u*(-6+t*(8-3*t)),h1=t*u*(-4+t*(7-3*t));
 const out=add(add(add(p.start,mul(sub(p.end,p.start),h)),mul(p.v0,T*h0)),mul(p.v1,T*h1));
 return add(add(out,[0,0,64*p.lift*t**3*(1-t)**3]),mul(p.normal,.5*p.retreat*T*T*u*(1-t)**3));
}
function capMargin(p){
 // Conservative cancellation slack for this bounded implementation only.
 // An external geometry reconstruction requires its OWN certified error
 // allowance. If scale or sampling is outside this artificial envelope,
 // the prefilter declines to reject, rather than extrapolating.
 if(!Number.isInteger(p.n)||p.n<3||p.n>240||!(p.dt>=1/1000&&p.dt<=1/60)||
 ![p.start,p.end,p.v0,p.v1,p.normal,p.prior].every(validVec)||
 ![p.lift,p.retreat].every(Number.isFinite))return Infinity;
 const T=p.n*p.dt,M=1+norm(p.start)+norm(p.end)+T*(norm(p.v0)+norm(p.v1))+
   Math.abs(p.lift)+.5*T*T*Math.abs(p.retreat)*norm(p.normal)+p.dt*norm(p.prior);
 if(M>4096)return Infinity;
 return 32768*Number.EPSILON*M/(p.dt*p.dt);
}
function cache(n,dt){
 const T=n*dt,B=Array.from({length:n+1},(_,j)=>basis(j/n,T));
 const first=B[1].map((a,i)=>(a-B[0][i])/dt);
 const second=B.map((row,j)=>j<2?null:row.map((a,i)=>(a-2*B[j-1][i]+B[j-2][i])/(dt*dt)));
 return {first,second};
}
function sampleAcceleration(p,c,j,w){
 const b=j===1?c.first:c.second[j],r0=b[0],r1=b[1],r2=b[2],r3=b[3],r4=b[4];
 const x=w[0][0]*r0+w[1][0]*r1+w[2][0]*r2+w[3][0]*r3+w[4][0]*r4;
 const y=w[0][1]*r0+w[1][1]*r1+w[2][1]*r2+w[3][1]*r3+w[4][1]*r4;
 const z=w[0][2]*r0+w[1][2]*r1+w[2][2]*r2+w[3][2]*r3+w[4][2]*r4;
 if(j===1)return Math.max(Math.hypot(x-p.v0[0],y-p.v0[1],z-p.v0[2]),Math.hypot(x-p.prior[0],y-p.prior[1],z-p.prior[2]))/p.dt;
 return Math.hypot(x,y,z);
}
function exactGuard(p,counter){
 let x=position(p,0),v=p.v0,peak=0;
 for(let j=1;j<=p.n;j++){
  if(counter)counter.guardSamples++;
  const y=position(p,j),u=mul(sub(y,x),1/p.dt);
  let a=norm(mul(sub(u,v),1/p.dt));
  if(j===1)a=Math.max(a,norm(mul(sub(u,p.prior),1/p.dt)));
  if(!Number.isFinite(a))return {ok:false,peak:Infinity};
  peak=Math.max(a,peak);x=y;v=u;
 }
 return {ok:peak<=cap,peak};
}
function prefilter(p,c,mode,counter){
 const margin=capMargin(p);
 if(!Number.isFinite(margin))return {reject:false,uncertain:true};
 if(mode===1){
  // Reference position/velocity differences ahead of expensive work.
  let x=position(p,0),v=p.v0,boundary=false;
  for(let j=1;j<=p.n;j++){
   counter.guardSamples++;
   const y=position(p,j),u=mul(sub(y,x),1/p.dt);
   let a=norm(mul(sub(u,v),1/p.dt));
   if(j===1)a=Math.max(a,norm(mul(sub(u,p.prior),1/p.dt)));
   if(a>cap+margin)return {reject:true,witness:j,acceleration:a,margin};
   boundary||=Math.abs(a-cap)<=margin;x=y;v=u;
  }return {reject:false,uncertain:boundary};
 }
 const w=weights(p);
 // Priority is only a cheap witness search, never a proof of feasibility.
 const sequence=[1,p.n,Math.round(p.n/5),Math.round(4*p.n/5),Math.round(p.n/2)];
 if(mode===4){
  let boundary=false;
  // A tiny finite set of possible violation witnesses; lack of a
  // witness isn't permission to pass any physical check.
  for(const j of sequence){
   counter.guardSamples++;
   const a=sampleAcceleration(p,c,j,w);
   if(a>cap+margin)return {reject:true,witness:j,acceleration:a,margin};
   boundary||=Math.abs(a-cap)<=margin;
  }
  return {reject:false,uncertain:boundary};
 }
 let boundary=false;
 const seq=mode===3?[...sequence,...Array.from({length:p.n},(_,i)=>i+1).filter(j=>!sequence.includes(j))]:Array.from({length:p.n},(_,i)=>i+1);
 for(const j of seq){
  counter.guardSamples++;
  const a=sampleAcceleration(p,c,j,w);
  if(a>cap+margin)return {reject:true,witness:j,acceleration:a,margin};
  boundary||=Math.abs(a-cap)<=margin;
 }
 return {reject:false,uncertain:boundary};
}
function orientedBox(p,x,j){
 const u=j/p.n,h=u*u*u*(10-15*u+6*u*u);
 const a=p.yaw0+(p.yaw1-p.yaw0)*h,b=p.pitch0+(p.pitch1-p.pitch0)*h;
 const A=[Math.cos(a)*Math.cos(b),Math.sin(a)*Math.cos(b),Math.sin(b)];
 const B=[-Math.sin(a),Math.cos(a),0],C=[-Math.cos(a)*Math.sin(b),-Math.sin(a)*Math.sin(b),Math.cos(b)];
 const axes=[A,B,C],r=[.13,.046,.038];
 const distance=q=>{const d=sub(q,x);return norm(axes.map((v,i)=>Math.max(0,Math.abs(dot(d,v))-r[i])));};
 const lowest=x[2]-axes.reduce((s,v,i)=>s+Math.abs(v[2])*r[i],0);
 const ball=add(p.ball,mul(p.ballV,j*p.dt)),other=add(p.other,mul(p.otherV,j*p.dt));
 const ankle=add(add(x,mul(A,-.07)),mul(C,.06)),hip=add(p.hip,mul(p.hipV,j*p.dt));
 // Exact rigid box/sphere distance at this artificial sample, conservative
 // reach/floor checks; not continuous collision or articulated human guards.
 return lowest>=-1e-10&&distance(ball)>=.105&&distance(other)>=.055&&norm(sub(ankle,hip))<=.95;
}
function reference(p,counter,guardFirst=false){
 let x=position(p,0),v=p.v0,peak=0;
 for(let j=1;j<=p.n;j++){
  const y=position(p,j);
  if(!guardFirst){counter.geometryCalls++;if(!orientedBox(p,y,j))return {ok:false,guard:'geometry'};}
  const u=mul(sub(y,x),1/p.dt);
  let a=norm(mul(sub(u,v),1/p.dt));
  if(j===1)a=Math.max(a,norm(mul(sub(u,p.prior),1/p.dt)));
  counter.guardSamples++;
  if(a>cap||!Number.isFinite(a))return {ok:false,guard:'acceleration'};
  if(guardFirst){counter.geometryCalls++;if(!orientedBox(p,y,j))return {ok:false,guard:'geometry'};}
  peak=Math.max(peak,a);x=y;v=u;
 }
 return {ok:true,peak};
}
function counter(){return {geometryCalls:0,guardSamples:0,cacheRows:0};}
function search(paths,mode,verify=false){
 const work=counter(),feasible=[],preRejected=[],witnesses=[],uncertain=[],validation=counter();
 let best=null,cacheMap=new Map(),falseRejects=0;
 for(let i=0;i<paths.length;i++){
  const p=paths[i];
  if(mode&&mode!==5){
   const key=p.n+':'+p.dt;
   if(mode!==1&&!cacheMap.has(key)){cacheMap.set(key,cache(p.n,p.dt));work.cacheRows+=p.n+1;}
   const test=prefilter(p,cacheMap.get(key),mode,work);
   if(test.reject){
    // Independent verification is excluded from proposed-path work.
    if(verify&&exactGuard(p,validation).ok)falseRejects++;
    preRejected.push(i);witnesses.push(test.witness);continue;
   }
   if(test.uncertain)uncertain.push(i);
  }
  const r=reference(p,work,mode===5);
  if(r.ok){feasible.push(i);if(!best||r.peak<best.peak)best={index:i,peak:r.peak};}
 }
 return {work,feasible,best,preRejected,witnesses,uncertain,falseRejects,verificationSamples:validation.guardSamples};
}
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function fixturePaths({seed,index}){
 const r=random(seed),n=[16,24,32,48,64,80,112,144][index%8],dt=1/[480,480,480,240][index%4];
 const angle=(r()-.5)*2*Math.PI,sgn=index%2?-1:1;
 const transform=([x,y,z])=>[Math.cos(angle)*x-Math.sin(angle)*sgn*y,Math.sin(angle)*x+Math.cos(angle)*sgn*y,z];
 const off=index%3===0?[55*(r()-.5),55*(r()-.5),0]:[0,0,0];
 const point=x=>add(transform(x),off),vx=4*(r()-.5),vy=3*(r()-.5);
 const s=[0,0,.18+r()*.03],e=[.15+.30*r(),.12*(r()-.5),.12+r()*.05];
 const v0=transform([vx,vy,.6*(r()-.5)]),v1=transform([.9*(r()-.5),.8*(r()-.5),.2*(r()-.5)]);
 const prior=add(v0,transform([(index%4===0?1.8:.8)*(r()-.5),.8*(r()-.5),.4*(r()-.5)]));
 const p={n,dt,start:point(s),v0,v1,prior,normal:transform([.8,.6,0]),yaw0:angle,yaw1:angle+sgn*.5*(r()-.5),
 pitch0:.25*(r()-.5),pitch1:.3*(r()-.5),ball:point([index%5===0?.25:.45,.12,.12]),ballV:transform([.2*(r()-.5),.1*(r()-.5),0]),
 other:point([-.05,.3,.10]),otherV:transform([.06,0,0]),hip:point([.1,-.06,.85]),hipV:transform([.25,0,0])};
 const paths=[];
 for(const dx of [-.14,-.07,0,.07,.14])for(const dy of [-.10,-.03,.04,.11])for(const lift of [0,.012,.038])for(const retreat of [-260,-130,0,130,260]){
  paths.push({...p,end:point(add(e,[dx,dy,0])),lift,retreat});
 }
 // Explicit near-threshold cases: construct a stationary endpoint path
 // whose discrete reference peak lies just below/on/above the guard.
 const q={...p,n:64,dt:1/480,v0:zero,v1:zero,prior:zero,lift:0,retreat:0,end:add(p.start,transform([1,0,0]))};
 const unit=exactGuard(q).peak;
 for(const offset of [-1e-6,0,1e-6,.02])paths.push({...q,end:add(p.start,transform([(cap+offset)/unit,0,0]))});
 return paths;
}
function evaluate({mode},fixture){
 if(![0,1,2,3,4,5].includes(mode)||!Number.isSafeInteger(fixture.seed)||!Number.isInteger(fixture.index)||fixture.index<0)return {ok:false,loss:1e9};
 const paths=fixturePaths(fixture),baseline=search(paths,0),trial=mode?search(paths,mode,true):baseline;
 const ok=!trial.falseRejects&&JSON.stringify(trial.feasible)===JSON.stringify(baseline.feasible)&&
  JSON.stringify(trial.best)===JSON.stringify(baseline.best)&&trial.work.geometryCalls<=baseline.work.geometryCalls;
 return {ok,loss:trial.work.geometryCalls,paths:paths.length,accepted:trial.feasible.length,
 baselineGeometryCalls:baseline.work.geometryCalls,...trial};
}
module.exports={evaluate,fixturePaths,search,cache,capMargin,position,exactGuard,sampleAcceleration,weights,prefilter};
