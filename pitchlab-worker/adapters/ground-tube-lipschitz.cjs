'use strict';
// Standalone artificial numerical model, not engine code or human data.
const {abs,min,max,hypot,cos,sin,PI}=Math,EPS=1e-9;
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,t)=>a.map(x=>x*t),norm=a=>hypot(...a),lerp=(a,b,u)=>a.map((x,i)=>x+(b[i]-x)*u),clamp=(x,a,b)=>max(a,min(b,x)),wrap=x=>Math.atan2(sin(x),cos(x)),vec=v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite);
function reach(b,c){
 if(!vec(b.p)||!vec(b.v)||!vec(b.w)||b.p[2]!==c.radius||b.v[2]!==0||!b.interior)return null;
 if(![c.dt,c.radius,c.cap,c.mass,c.aeroScale,c.coeffBound,c.gravity,c.muGround,c.muRoll].every(x=>Number.isFinite(x)&&x>=0)||c.mass===0||c.cap===0||c.dt===0)return null;
 const aero=c.coeffBound*c.aeroScale*c.cap*c.cap/c.mass;
 if(!(c.gravity>aero))return null;
 if(b.v.every(x=>x===0)&&b.w.every(x=>x===0))return {radius:0,aero,acceleration:0};
 const acceleration=aero+(c.muGround+c.muRoll)*(c.gravity+aero),speed=norm(b.v)+acceleration*c.dt;
 if(speed>c.cap)return null;
 return {radius:speed*c.dt+1e-12,aero,acceleration};
}
// Independent adversarial artificial support-step family: 1 or 2 pieces, bounded
// horizontal aero and normal load, separate sliding and rolling impulses,
// trapezoidal translation; returns all intermediate path endpoints. The
// stochastic coefficients do NOT claim to be a production aero/ball model.
function preview(b,c,seed){
 const out=[],rand=rng(seed),s=rand(),durations=seed%2?[c.dt*s,c.dt*(1-s)]:[c.dt];
 let p=b.p.slice(),v=b.v.slice();
 if(b.v.every(x=>x===0)&&b.w.every(x=>x===0))return durations.map(()=>({p:p.slice(),v:v.slice()}));
 for(const h of durations){
  const f=c.coeffBound*c.aeroScale*norm(v)**2/c.mass,ang=rand()*2*PI;
  const va=add(v,[f*cos(ang)*h,f*sin(ang)*h,0]),load=c.gravity+f*(2*rand()-1);
  const t=rand()*2*PI,slip=mul([cos(t),sin(t),0],c.muGround*load*h*rand());
  let v1=add(va,slip),l=norm(v1);
  if(l>0)v1=mul(v1,max(0,1-c.muRoll*load*h*rand()/l));
  p=add(p,mul(add(v,v1),h*.5));p[2]=b.p[2];out.push({p:p.slice(),v:v1.slice()});v=v1;
 }
 return out;
}
function pose(a,b,u){return {p:lerp(a.p,b.p,u),yaw:a.yaw+wrap(b.yaw-a.yaw)*u,pitch:a.pitch+(b.pitch-a.pitch)*u,free:a.free};}
function pivot(sh,f){return f.free?0:f.pitch>=0?sh.pivots[0]:sh.pivots[1];}
function world(sh,f,x){
 const k=pivot(sh,f),p=f.pitch,c=cos(p),s=sin(p),y=f.yaw,C=cos(y),S=sin(y);
 const a=k+c*(x[0]-k)-s*x[2],v=x[1],z=s*(x[0]-k)+c*x[2];
 return add(f.p,[sh.h*(C*a-S*v),sh.h*(S*a+C*v),sh.h*z]);
}
function distance(sh,f,b,work){
 if(work)work.distances++;
 const k=pivot(sh,f),q=mul(sub(b,f.p),1/sh.h),C=cos(f.yaw),S=sin(f.yaw),u=C*q[0]+S*q[1]-k,v=-S*q[0]+C*q[1],z=q[2],c=cos(f.pitch),s=sin(f.pitch);
 const local=[k+c*u+s*z,v,-s*u+c*z];
 return sh.h*norm(local.map((x,i)=>x-clamp(x,sh.lo[i],sh.hi[i])));
}
function queryLower(sh,f,b,c,work){
 // Conservative expanded local box fallback, as in the producer contract.
 // For this illustrative box, an exact solid gap produces the same lower
 // bound as a boundary gap only outside solid; never assert inside clearance.
 const k=pivot(sh,f),q=mul(sub(b,f.p),1/sh.h),C=cos(f.yaw),S=sin(f.yaw),u=C*q[0]+S*q[1]-k,v=-S*q[0]+C*q[1],z=q[2],co=cos(f.pitch),si=sin(f.pitch),x=[k+co*u+si*z,v,-si*u+co*z],e=c.radius/sh.h+sh.padding;
 if(x.some((v,i)=>v<sh.lo[i]-e||v>sh.hi[i]+e)){work.boxFallback++;return sh.h*sh.padding;}
 return distance(sh,f,b,work)-c.radius;
}
function corners(sh){const a=[];for(let k=0;k<8;k++)a.push(sh.lo.map((x,i)=>(k>>i&1)?sh.hi[i]:x));return a;}
function bounds(sh,k){
 let yaw=0,pitch=0;for(const x of corners(sh)){
  pitch=max(pitch,hypot(x[0]-k,x[2]));
  yaw=max(yaw,abs(k)+hypot(x[0]-k,x[1],x[2]));
 }
 return [yaw+1e-10,pitch+1e-10];
}
function displacement(f,mode,lo,hi,stats){
 const sh=f.sh,a=f.a,b=f.b,tlo=a.pitch+(b.pitch-a.pitch)*lo,thi=a.pitch+(b.pitch-a.pitch)*hi;
 let k=a.free?[0]:mode===2&&min(tlo,thi)>=0?[sh.pivots[0]]:mode===2&&max(tlo,thi)<=0?[sh.pivots[1]]:sh.pivots;
 const B=mode===0?f.coarse: k.reduce((q,p)=>{const b=f.boundsByPivot[String(p)];return [max(q[0],b[0]),max(q[1],b[1])];},[0,0]);
 stats.boundCalls++;
 return (norm(sub(a.p,b.p))+sh.h*(B[0]*abs(wrap(b.yaw-a.yaw))+B[1]*abs(b.pitch-a.pitch)))*(hi-lo);
}
function domain(f){
 const {sh,a,b,ball,c}=f;
 if(!sh||!vec(sh.lo)||!vec(sh.hi)||!sh.lo.every((x,i)=>x<sh.hi[i])||!Number.isFinite(sh.h)||sh.h<=0||!Number.isFinite(sh.padding)||!(sh.padding>0)||!Array.isArray(sh.pivots)||sh.pivots.length!==2||!sh.pivots.every(Number.isFinite)||!vec(a.p)||!vec(b.p)||![a.yaw,b.yaw,a.pitch,b.pitch].every(Number.isFinite)||a.free!==b.free||abs(a.pitch)>PI/2||abs(b.pitch)>PI/2)return null;
 const r=reach(ball,c);if(!r||!vec(f.endpoint)||norm(sub(f.endpoint,ball.p))>r.radius+1e-10)return null;
 return r.radius;
}
function work(){return {samples:0,distances:0,boxFallback:0,boundCalls:0,depthLimit:0,budgetHit:0,domainUnknown:0,endpointClear:0,midpointClear:0};}
function classify(f,mode,w,budget=f.budget){
 const r=domain(f);
 if(r===null){w.domainUnknown++;return 'unknown';}
 function sample(u){if(w.samples>=budget){w.budgetHit++;return -Infinity;}w.samples++;return queryLower(f.sh,pose(f.a,f.b,u),f.ball.p,f.c,w)-r;}
 function interval(lo,hi,depth,a,b){
  const span=displacement(f,mode,lo,hi,w);
  if(a!==undefined&&b!==undefined&&(a+b-span)/2>=EPS){w.endpointClear++;return true;}
  const u=(lo+hi)/2,gap=sample(u);
  if(gap-span/2>=EPS){w.midpointClear++;return true;}
  if(gap<=EPS||depth===12){if(depth===12)w.depthLimit++;return false;}
  if(a===undefined){a=sample(lo);b=sample(hi);}
  if((a+b-span)/2>=EPS){w.endpointClear++;return true;}
  return interval(lo,u,depth+1,a,gap)&&interval(u,hi,depth+1,gap,b);
 }
 return interval(0,1,0)?'clear':'unknown';
}
function independentDistance(sh,f,ball){
 const cornersWorld=world(sh,f,sh.lo),axes=[0,1,2].map(i=>{
  const x=sh.lo.slice();x[i]=sh.hi[i];const v=sub(world(sh,f,x),cornersWorld),l=norm(v);
  return {n:mul(v,1/l),l};
 });
 const d=sub(ball,cornersWorld),outside=axes.map(({n,l})=>{const a=n.reduce((s,x,i)=>s+x*d[i],0);return a-clamp(a,0,l);});
 return norm(outside);
}
function oracle(f,n=128){ // independent actual-solid, swept worst tube probe; falsification only.
 const r=domain(f);if(r===null)return {available:false,minimum:null};
 let lower=Infinity;for(let i=0;i<=n;i++)lower=min(lower,independentDistance(f.sh,pose(f.a,f.b,i/n),f.ball.p)-f.c.radius-r);
 return {available:true,minimum:lower};
}
const rng=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
function fixture(rec,j){
 const r=rng((rec.seed+Math.imul(j+1,124587))>>>0),s=r()>.5?1:-1;
 const sh={h:.8+1.1*r(),lo:[-.07-.08*r(),-.04-.03*r(),0],hi:[.09+.07*r(),.04+.035*r(),.06+.045*r()],pivots:[-.035-.045*r(),.06+.09*r()],padding:.015+.015*r()};
 const c={dt:1/(300+50*r()),radius:.07+.05*r(),cap:.4+.2*r(),mass:.25+.6*r(),aeroScale:.02+.03*r(),coeffBound:1+.7*r(),gravity:7+3*r(),muGround:.1+.3*r(),muRoll:.01+.04*r()};
 const boundsByPivot={};for(const k of [0,...sh.pivots])boundsByPivot[String(k)]=bounds(sh,k);
 const coarse=[max(...Object.values(boundsByPivot).map(x=>x[0]))*(1.25+.4*r()),max(...Object.values(boundsByPivot).map(x=>x[1]))*(1.3+.5*r())];
 const bp=[(r()-.5)*(rec.family?80:10),(r()-.5)*10,c.radius],yaw=(r()-.5)*6,pitch=s*(.02+1.3*r()),free=j%4===0,a={p:bp.slice(),yaw,pitch,free},b={p:bp.slice(),yaw:yaw+(r()-.5)*.18,pitch:clamp(pitch+(r()-.5)*.3,-PI/2,PI/2),free};
 if(j%9===0){a.pitch=-.02;b.pitch=.02;}
 const theta=r()*2*PI,angle=r()*2*PI,ball={p:bp,v:mul([cos(theta),sin(theta),0],c.cap*.85*r()),w:[r()*5,r()*5,r()*10],interior:true};
 const targetGap=j%6===0?-.005:j%6===1?.0001:j%6===2?.004:j%6===3?.015:j%6===4?.07:.25;
 // Place a transformed box corner near the ball in a wide range of collision
 // and clearance situations, retaining signed-pivot transitions and yaw.
 const x=[sh.hi[0],sh.hi[1],sh.hi[2]],w=world(sh,a,x),d=add([cos(angle)*(c.radius+targetGap),sin(angle)*(c.radius+targetGap),0],sub(bp,w));
 a.p=add(a.p,d);b.p=add(add(b.p,d),[(r()-.5)*.08,(r()-.5)*.08,.04*(r()-.5)]);
 if(j%11===0){ball.v=[0,0,0];ball.w=[0,0,0];}
 if(j%17===0)b.free=!a.free;if(j%19===0)ball.v[2]=.02;if(j%23===0)ball.interior=false;if(j%29===0)ball.v[0]=c.cap*1.2;
 const pre=preview(ball,c,(rec.seed+j)>>>0),endpoint=pre.at(-1).p.slice();
 if(j%31===0)endpoint[0]+=.3;
 return {sh,c,a,b,ball,endpoint,preview:pre,coarse,boundsByPivot,budget:j%8===0?9:96};
}
function evaluate({mode},rec){
 if(![0,1,2].includes(mode)||!Number.isSafeInteger(rec.seed)||![0,1].includes(rec.family))return {ok:false,loss:1e9};
 const rows=[];let loss=0;
 for(let j=0;j<32;j++){
  const f=fixture(rec,j),base=work(),trial=work(),a=classify(f,0,base),b=classify(f,mode,trial),o=oracle(f);
  const r=reach(f.ball,f.c);
  const tubeExceeded=r!==null&&f.preview.some(x=>norm(sub(x.p,f.ball.p))>r.radius+1e-10);
  const falseClear=b==='clear'&&(!o.available||o.minimum<=0),lostBaselineClear=a==='clear'&&b!=='clear';
  rows.push({a,b,base,trial,oracle:o,tubeExceeded,falseClear,lostBaselineClear,additionalClear:a!=='clear'&&b==='clear'});
  // Penalize uncertified states by the fixed cost of the unchanged fallback.
  // This prevents winning via premature 'unknown' and does not claim CPU time.
  loss+=(trial.samples+(b==='unknown'?f.budget:0))/max(1,base.samples+(a==='unknown'?f.budget:0));
 }
 return {ok:rows.every(x=>!x.tubeExceeded&&!x.falseClear&&!x.lostBaselineClear),loss:loss/rows.length,rows,views:rows.length,lostBaselineClear:rows.filter(x=>x.lostBaselineClear).length,falseClear:rows.filter(x=>x.falseClear).length,additionalClear:rows.filter(x=>x.additionalClear).length};
}
module.exports={reach,preview,world,pose,distance,independentDistance,bounds,displacement,domain,work,classify,oracle,fixture,evaluate};
