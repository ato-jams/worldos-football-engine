'use strict';
// Public artificial fixed-positive-load support transition. The caller may
// reject only this proposed contact mask and fixed requested wrench at this tick.
// Replanning, continued dual support, other force, another timestep, dynamic
// roll/pitch moment and yaw are NOT excluded. Geometry is a synthetic flat
// pressure patch. No private runtime code, parameters or data.
const eps=1e-10, add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),dot=(a,b)=>a[0]*b[0]+a[1]*b[1],norm=a=>Math.hypot(...a),cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
const finite=x=>typeof x==='number'&&Number.isFinite(x),vec=(x,n)=>Array.isArray(x)&&x.length===n&&x.every(y=>finite(y)&&Math.abs(y)<1e4);
function scope(f){
 if(!f||f.knownFlat!==true||f.fixedForce!==true||f.zeroHorizontalMoment!==true||f.constantWithinTick!==true||
 ![f.N,f.mass,f.g,f.h,f.dt,f.rate,f.mu,f.vz,f.dragZ].every(finite)||f.N<20||f.N>2500||f.mass<20||f.mass>180||f.g<8||f.g>12||f.h<.35||f.h>2||f.dt<.001||f.dt>.02||f.rate<0||f.rate>20||f.mu<0||f.mu>2||
 !vec(f.p,2)||!vec(f.v,2)||!vec(f.drag,2)||!vec(f.F,2)||!vec(f.old,2)||!vec(f.cap,2)||
 !f.old.every(x=>x>=0)||f.old[0]+f.old[1]<=1e-6||!f.cap.every(x=>x>=0)||!Array.isArray(f.mask)||f.mask.length!==2||!f.mask.every(x=>typeof x==='boolean')||
 !Array.isArray(f.patch)||f.patch.length!==2||!f.patch.every(p=>Array.isArray(p)&&p.length>=3&&p.length<=12&&p.every(x=>vec(x,2))))
 return false;
 return true;
}
function marginHull(poly,p){return poly.length<3?-Infinity:Math.min(...poly.map((a,i)=>{const b=poly[(i+1)%poly.length];return cross(a,b,p)/norm(sub(b,a));}));}
function hull(points,ops){
 const p=points.map(x=>x.slice()).sort((a,b)=>a[0]-b[0]||a[1]-b[1]).filter((a,i,q)=>!i||a[0]!==q[i-1][0]||a[1]!==q[i-1][1]);
 const half=a=>{let h=[];for(const x of a){while(h.length>=2){ops.edges++;if(cross(h.at(-2),h.at(-1),x)>0)break;h.pop()}h.push(x)}return h};
 return half(p).slice(0,-1).concat(half(p.slice().reverse()).slice(0,-1));
}
function state(f){
 const a=mul(add(f.F,f.drag),1/f.mass),p=add(add(f.p,mul(f.v,f.dt)),mul(a,.5*f.dt*f.dt)),v=add(f.v,mul(a,f.dt)),h=f.h+f.vz*f.dt+.5*(f.N/f.mass-f.g+f.dragZ/f.mass)*f.dt*f.dt,tau=Math.sqrt(Math.max(.35,h)/f.g);
 return {p,cp:add(p,mul(v,tau)),cop:sub(f.p,mul(f.F,f.h/f.N))};
}
// The load interval is intersected with (never overwritten by) topology.
// Fixing a zero load on a released foot requires that w can reach 0 at
// this dt, before geometry. The previous share is obtained from actual
// measured-in-simulation foot forces, not the old planning share.
function interval(f){
 const old=f.old[0]/(f.old[0]+f.old[1]),r=f.rate*f.dt;
 return {lo:Math.max(0,old-r,1-f.cap[1]/f.N,f.mask[1]?0:1),
         hi:Math.min(1,old+r,f.cap[0]/f.N,f.mask[0]?1:0)};
}
function classify(f,mode=0){
 let ops={pairs:0,edges:0,hulls:0,loadChecks:0,earlyLoad:0};
 const out=(state,reason)=>({state,reason,...ops});
 if(!scope(f))return out('unknown','premise');
 const [A,B]=f.patch,points=f.patch.flatMap((p,i)=>f.mask[i]?p:[]),n=f.mask.filter(Boolean).length;
 const I=interval(f),s=state(f),margin=n===2?.001:.008;
 ops.loadChecks++;
 if(mode&&(!n||I.hi<I.lo-eps)){ops.earlyLoad++;return out('reject','load-transition');}
 
 // Separate actual contact-mask hull and load-weighted pressure hull.
 // Every surviving geometry check is the reference.
 ops.hulls++;const H=hull(points,ops);
 if(!n||I.hi<I.lo-eps)return out('reject','load-transition');
 if(I.hi<I.lo)return out('unknown','load-boundary');
 const P=[];
 if(n===2){for(const w of [I.lo,I.hi])for(const a of A)for(const b of B){ops.pairs++;P.push(add(mul(a,w),mul(b,1-w)));}}
 else P.push(...(f.mask[0]?A:B));
 const W=mode===2&&n===1?H:(ops.hulls++,hull(P,ops));
 if(norm(f.F)>f.mu*f.N+eps||marginHull(W,s.cop)<-eps||marginHull(H,s.p)<margin-eps||marginHull(H,s.cp)<margin-eps)return out('reject','support-force');
 return out('admit','numerical-fixed-force');
}
function rng(seed){return ()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};}
function cases(spec){
 const r=rng(spec.seed),out=[];
 for(let i=0;i<(spec.count||180);i++){
  const mass=45+50*r(),g=9.81,N=mass*g*(.72+.58*r()),h=.65+.55*r(),family=spec.family||0,dt=family?.0015+.003*r():.001+.0025*r(),rate=2.1+2.2*r();
  const ang=r()*6.28,co=Math.cos(ang),si=Math.sin(ang),origin=[r()-.5,r()-.5],rot=p=>add(origin,[co*p[0]-si*p[1],si*p[0]+co*p[1]]);
  const rec=(x,y,a,b)=>[[-a,-b],[-a,b],[a,b],[a,-b]].map(q=>rot([x+q[0],y+q[1]]));
  const patch=[rec(.04*r(),-.09-.07*r(),.09+.05*r(),.037+.012*r()),rec(.04*r(),.09+.07*r(),.09+.05*r(),.037+.012*r())];
  const mask=i%43===42?[false,false]:i%9===0?[true,true]:i%2?[true,false]:[false,true];
  const w=mask[0]&&mask[1]?.2+.6*r():mask[0]?1:0;
  const near=i%4===0||i%9===0;
  let oldW=near?Math.min(1,Math.max(0,w+(r()-.5)*rate*dt)):r();
  const prevN=N*(.8+.4*r()),old=[prevN*oldW,prevN*(1-oldW)],cap=[(i%11===0?.8:1.15)*N,(i%13===0?.7:1.16)*N];
  const ctr=p=>mul(p.reduce(add,[0,0]),1/p.length),cop=add(mul(ctr(patch[0]),w),mul(ctr(patch[1]),1-w));
  const bad=i%6===1;
  const q=bad?add(cop,sub(rot([.18*(r()-.5),.16]),origin)):cop;
  const F=mul(sub(q,cop),N/h),v=bad?[.4*(r()-.5),.7*(r()-.5)]:[.005*(r()-.5),.005*(r()-.5)];
  const f={knownFlat:true,fixedForce:true,zeroHorizontalMoment:true,constantWithinTick:true,N,mass,g,h,dt,rate,mu:.62,p:q,v,drag:[0,0],vz:0,dragZ:0,F,old,cap,mask,patch};
  if(i%79===78)f.knownFlat=false;
  out.push(f);
 }
 return out;
}
function evaluate(profile,spec){
 let loss=0,falseAccept=0,falseReject=0,parity=0,cnts={admit:0,reject:0,unknown:0},ops={pairs:0,edges:0,hulls:0,loadChecks:0,earlyLoad:0};
 for(const f of cases(spec)){const ref=classify(f,0),q=classify(f,profile.mode);cnts[q.state]++;for(const k in ops)ops[k]+=q[k];if(q.state!==ref.state){parity++;if(q.state==='admit')falseAccept++;if(q.state==='reject')falseReject++;}}
 // Heterogeneous, declared work proxy; not elapsed time or game speed.
 loss=(ops.pairs+ops.edges+10*ops.hulls+ops.loadChecks)/(spec.count||180);
 return {ok:!parity&&!falseAccept&&!falseReject,loss,parity,falseAccept,falseReject,counts:cnts,...ops};
}
module.exports={scope,interval,state,classify,cases,evaluate};
