'use strict';
module.exports=(function(){
 const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
 const add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]),scale=(a,k)=>a.map(v=>v*k),dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),norm=a=>Math.hypot(...a),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
 const polynomial=(p,t)=>((p[3]*t+p[2])*t+p[1])*t+p[0];
 const rng=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/4294967296);
 // Synthetic local-coordinate frame. All supported paths have interior
 // planar projections; a separate exact cubic-extrema oracle is valid there.
 function fixture(record){
  const r=rng(record.seed),pick=(lo,hi)=>lo+r()*(hi-lo),H=pick(.8,2.2),h=record.family?pick(1/4000,1/75):pick(1/1000,1/200),rad=pick(.075,.15)/H;
  const az=pick(-Math.PI,Math.PI),el=pick(-1.4,1.4),e1=[Math.cos(az),Math.sin(az),0],e2=[-Math.sin(az)*Math.cos(el),Math.cos(az)*Math.cos(el),Math.sin(el)],n=cross(e1,e2);
  const o=[pick(-12,12),pick(-12,12),pick(-3,3)],L=pick(.3,.6),loc=(x,y,z)=>add(add(add(o,scale(e1,x)),scale(e2,y)),scale(n,z)),tri=[loc(-L,-L,0),loc(L,-L,0),loc(0,L,0)];
  const x=[pick(-.04,.04)*L,pick(-.06,.06)*L,pick(-.03,.03)*L,pick(-.015,.015)*L],y=[pick(-.04,.04)*L,pick(-.06,.06)*L,pick(-.03,.03)*L,pick(-.015,.015)*L];
  const gap=10**pick(-8,-4),c=pick(.0003,.018),d=pick(.008,.08),u=pick(.15,.85),q=rad;
  let z,scope='smooth-supported-single-segment',sign=r()<.15?-1:1;
  switch(record.scenario){
   case 'opening':z=[q+gap,d,c,0];break;
   case 'closing':z=[q+gap+d+c,-d-2*c,c,0];break;
   case 'tangent':z=[q+c*u*u,-2*c*u,c,0];break;
   case 'near-tangent':z=[q+gap+c*u*u,-2*c*u,c,0];break;
   case 'penetration':z=[q+c*u*u-gap*10,-2*c*u,c,0];break;
   case 'linear':z=[q+gap,d,0,0];x[2]=x[3]=y[2]=y[3]=0;break;
   case 'cubic':z=[q+gap,d,c*.5,-c];break;
   case 'endpoint-touch':z=[q,d,c,0];break;
   case 'endpoint-near':z=[q+1e-12,d,c,0];break;
   case 'cross-plane':z=[q+gap,-2*(q+gap),0,0];break;
   case 'unsupported':z=[q+gap,d,c,0];scope=record.family?'pitch-pivot-crossing':'possible-slide-roll-transition';break;
   case 'outside':z=[q+gap,d,c,0];x[0]=2*L;break;
   case 'invalid-curvature':z=[q+gap,d,c,0];break;
   default:throw Error('unknown scenario');
  }
  z=z.map(a=>a*sign);const coeff=[x,y,z];
  const acceleration=t=>coeff.map(p=>(2*p[2]+6*p[3]*t)/(h*h));
  const trueC=Math.max(norm(acceleration(0)),norm(acceleration(1))),bound=trueC*pick(1.001,1.3);
  const C=record.scenario==='invalid-curvature'?trueC*.5:bound;
  // Production-scale roundoff floor and 512ulp arithmetic allowance, here
  // driven only by artificial normalized path coefficients and triangle data.
  const arithmeticScale=Math.max(1,H,...o.map(v=>Math.abs(v*H)),...coeff.map(p=>p.reduce((s,v)=>s+Math.abs(v)*H,0)));
  const roundoff=Math.max(1e-10,arithmeticScale*Number.EPSILON*512)/H;
  const budget=[7,19,65,129,2048][record.index%5];
  return {record,H,h,rad,tri,coeff,C,trueC,loc,scope,roundoff,budget,L};
 }
 function scope(f){
  if(f.scope!=='smooth-supported-single-segment')return f.scope;
  if(!Number.isFinite(f.C)||f.C<0||f.C+1e-9<f.trueC)return 'invalid-curvature-bound';
  // Interval power-coefficient enclosure (sufficient scope, not a physical
  // claim). This keeps every planar projection strictly inside the triangle.
  const [x,y]=f.coeff.map(p=>p.reduce((s,v)=>s+Math.abs(v),0));
  if(!(x<f.L*.2&&y<f.L*.2))return 'outside-interior-oracle-scope';
  if(![f.H,f.h,f.rad,f.roundoff].every(v=>Number.isFinite(v)&&v>0))return 'invalid-domain';
  return null;
 }
 function lowerProjection(a,b,k,mode){
  const m=Math.min(a,b),old=m-k*.25;
  if(mode===0)return old;
  const d=Math.abs(a-b);
  // Exact minimum of the convex lower envelope:
  // (1-u)a+ub − k*u*(1-u), k = C*intervalSeconds²/2.
  // No division when the minimum is attained at an endpoint.
  const tight=d>=k?m:m-.25*k*((k-d)/k)**2;
  return Math.max(old,tight);
 }
 function closestTriangle(p,tri){
  const [a,b,c]=tri,ab=sub(b,a),ac=sub(c,a),normal=cross(ab,ac),v=sub(p,a),n2=dot(normal,normal),proj=sub(p,scale(normal,dot(v,normal)/n2));
  const w=sub(proj,a),aa=dot(ab,ab),cc=dot(ac,ac),abac=dot(ab,ac),den=aa*cc-abac*abac;
  const s=(cc*dot(w,ab)-abac*dot(w,ac))/den,t=(aa*dot(w,ac)-abac*dot(w,ab))/den;
  if(s>=0&&t>=0&&s+t<=1)return proj;
  const onSeg=(a,b)=>{const d=sub(b,a);return add(a,scale(d,clamp(dot(sub(p,a),d)/dot(d,d),0,1)));};
  return [onSeg(a,b),onSeg(b,c),onSeg(c,a)].sort((a,b)=>norm(sub(p,a))-norm(sub(p,b)))[0];
 }
 function classify(f,mode){
  const reason=scope(f);if(reason)return {state:'unsupported',reason,samples:0,intervals:0,maxDepth:0,minBound:null};
  const cache=new Map();let samples=0,intervals=0,maxDepth=0,minBound=Infinity;
  function sample(t){
   if(cache.has(t))return cache.get(t);
   if(samples>=f.budget)return null;
   const p=f.loc(...f.coeff.map(q=>polynomial(q,t)));samples++;cache.set(t,p);return p;
  }
  function cert(lo,hi,x,y,depth){
   if(!x||!y||depth>12)return false;
   intervals++;maxDepth=Math.max(maxDepth,depth);
   const mid=(lo+hi)/2,m=sample(mid);
   if(!m)return false;
   const v=closestTriangle(m,f.tri),delta=sub(m,v),dist=norm(delta);
   if(!(dist>f.rad+f.roundoff))return false;
   const n=scale(delta,1/dist);
   if(f.tri.some(p=>dot(sub(p,v),n)>f.roundoff))return false;
   const a=dot(sub(x,v),n),b=dot(sub(y,v),n),k=.5*f.C*(f.h*(hi-lo))**2;
   const lower=lowerProjection(a,b,k,mode)-2*f.roundoff-f.rad;
   if(lower>0){minBound=Math.min(minBound,lower*f.H);return true;}
   return cert(lo,mid,x,m,depth+1)&&cert(mid,hi,m,y,depth+1);
  }
  const clear=cert(0,1,sample(0),sample(1),0);
  return {state:clear?'clear':'unknown',reason:clear?null:'unseparated-or-budget',samples,intervals,maxDepth,minBound:clear?minBound:null};
 }
 // Independent exact cubic extrema in a separate signed-normal basis.
 // No midpoint-plane computation or curvature envelope. Because the
 // projected path stays interior, distance to the triangle is |z(u)|.
 function oracle(f){
  const why=scope(f);if(why)return {available:false,reason:why,gap:null};
  const z=f.coeff[2],A=3*z[3],B=2*z[2],C=z[1],times=[0,1];
  if(Math.abs(A)<1e-30){if(Math.abs(B)>1e-30)times.push(-C/B);}
  else{const D=B*B-4*A*C;if(D>=0){
   const q=-.5*(B+(B<0?-1:1)*Math.sqrt(D));
   if(q!==0)times.push(q/A,C/q);else times.push(-B/(2*A));
  }}
  const values=times.filter(t=>t>=0&&t<=1).map(t=>z[0]+z[1]*t+z[2]*t*t+z[3]*t*t*t);
  const lo=Math.min(...values),hi=Math.max(...values);
  const gap=lo<=0&&hi>=0?-f.rad:Math.min(Math.abs(lo),Math.abs(hi))-f.rad;
  return {available:true,gap:gap*f.H,clear:gap>1e-12};
 }
 function evaluate(profile,record){
  if(![0,1].includes(profile.mode))throw Error('invalid mode');
  const f=fixture(record),base=classify(f,0),trial=classify(f,profile.mode),o=oracle(f);
  const falseClear=Number(trial.state==='clear'&&(!o.available||!o.clear)),baselineFalseClear=Number(base.state==='clear'&&(!o.available||!o.clear));
  const falseUnknown=Number(o.available&&o.clear&&trial.state!=='clear'),baselineFalseUnknown=Number(o.available&&o.clear&&base.state!=='clear');
  const lostBaselineClear=Number(base.state==='clear'&&trial.state!=='clear'),additionalClear=Number(base.state!=='clear'&&trial.state==='clear');
  const supported=o.available,loss=supported?trial.samples+(trial.state==='unknown'?f.budget:0):0;
  const ok=!baselineFalseClear&&!falseClear&&!lostBaselineClear&&falseUnknown<=baselineFalseUnknown&&trial.samples<=base.samples&&(!supported?trial.state==='unsupported':true);
  return {ok,loss,scenario:record.scenario,state:trial.state,samples:trial.samples,baseSamples:base.samples,intervals:trial.intervals,maxDepth:trial.maxDepth,minBound:trial.minBound,oracleGap:o.gap,scope:supported?'supported-synthetic':o.reason,budget:f.budget,falseClear,falseUnknown,baselineFalseUnknown,lostBaselineClear,additionalClear};
 }
 return {fixture,scope,lowerProjection,classify,oracle,evaluate};
})();
