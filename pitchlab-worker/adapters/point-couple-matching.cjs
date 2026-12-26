'use strict';
// Public artificial fixed-pressure point-contact witness. Flat contact points
// with known normals n_i and tangent forces t_i. Pairs only within one foot,
// equal/opposite tangent increments perpendicular to a chord; a pair uses
// two points, and matching endpoints are disjoint. This is a constructive
// subset of the full coupled contact wrench, not a complete feasibility oracle.
// No private source, inputs, or measured human quantities.
const E=1e-10, add=(a,b)=>[a[0]+b[0],a[1]+b[1]], mul=(a,s)=>[s*a[0],s*a[1]], dot=(a,b)=>a[0]*b[0]+a[1]*b[1], cross=(a,b)=>a[0]*b[1]-a[1]*b[0];
const vec=v=>Array.isArray(v)&&v.length===2&&v.every(x=>Number.isFinite(x)&&Math.abs(x)<=1e5);
function scope(f){
 return f?.knownPressure===true&&f.flat===true&&Number.isFinite(f.mu)&&f.mu>=0&&f.mu<=2&&Number.isFinite(f.request)&&Math.abs(f.request)<1e6&&
 Array.isArray(f.feet)&&f.feet.length===2&&f.feet.every(a=>Array.isArray(a)&&a.length<=8&&a.every(p=>vec(p.p)&&vec(p.t)&&Number.isFinite(p.n)&&p.n>=0&&p.n<=2500&&Math.hypot(...p.t)<=f.mu*p.n+E))&&f.feet.flat().reduce((s,p)=>s+p.n,0)>E;
}
function cap(t,R,d){
 const x=dot(t,d);return Math.max(0,Math.sqrt(Math.max(0,R*R-dot(t,t)+x*x))-x);
}
function edges(a,mu,ops){
 const q=[];
 for(let j=0;j<a.length;j++)for(let k=j+1;k<a.length;k++){
  ops.edgeChecks++;
  const U=a[j],V=a[k],r=[U.p[0]-V.p[0],U.p[1]-V.p[1]],len=Math.hypot(...r);
  if(U.n<E||V.n<E||len<E)continue;
  const d=[-r[1]/len,r[0]/len],neg=mul(d,-1);
  const plus=Math.min(cap(U.t,mu*U.n,d),cap(V.t,mu*V.n,neg));
  const minus=Math.min(cap(U.t,mu*U.n,neg),cap(V.t,mu*V.n,d));
  q.push({j,k,d,len,plus,minus,p:len*plus,m:len*minus});
 }
 return q;
}
function greedy(q,which,ops){
 const rank=e=>which==='span'?e.p+e.m:e[which];const order=q.slice().sort((a,b)=>{ops.compares++;return rank(b)-rank(a)||a.j-b.j||a.k-b.k;});
 const used=new Set(),out=[];
 for(const e of order){ops.edgeVisits++;if(!used.has(e.j)&&!used.has(e.k)){used.add(e.j);used.add(e.k);out.push(e)}}
 return out;
}
function value(a,sgn){return a.reduce((s,e)=>s+e[sgn],0);}
function optimum(q,count,sgn,ops){
 const lookup=Array.from({length:count},()=>[]);for(const e of q)lookup[e.j].push(e);
 const seen=new Map([[0,{v:0,e:[]}]]);
 function dp(mask){
  if(seen.has(mask))return seen.get(mask);
  ops.states++;
  let j=0;while(!(mask&(1<<j)))j++;
  let reduced=mask^(1<<j),best=dp(reduced);
  for(const x of lookup[j])if(reduced&(1<<x.k)){
   ops.transitions++;const tail=dp(reduced^(1<<x.k)),v=x[sgn]+tail.v;
   if(v>best.v)best={v,e:[x,...tail.e]};
  }
  seen.set(mask,best);return best;
 }
 return dp((1<<count)-1).e;
}
function torsion(feet){return feet.reduce((s,a)=>s+a.reduce((m,x)=>m+cross(x.p,x.t),0),0);}
function check(f,W,target){
 let maxForce=0,maxCone=0,preserve=true;
 for(let i=0;i<f.feet.length;i++){
  let dx=0,dy=0;
  for(let j=0;j<f.feet[i].length;j++){
   const a=f.feet[i][j],b=W[i][j];if(a.n!==b.n||a.p[0]!==b.p[0]||a.p[1]!==b.p[1])preserve=false;
   dx+=b.t[0]-a.t[0];dy+=b.t[1]-a.t[1];maxCone=Math.max(maxCone,Math.hypot(...b.t)-f.mu*a.n);
  }
  maxForce=Math.max(maxForce,Math.hypot(dx,dy));
 }
 let momentResidual=Math.abs(torsion(W)-target);
 return {ok:preserve&&maxForce<1e-7&&maxCone<1e-7&&momentResidual<1e-7,maxForce,maxCone,momentResidual};
}
function solve(f,mode=0){
 let ops={edgeChecks:0,compares:0,edgeVisits:0,states:0,transitions:0,fallbacks:0};
 if(!scope(f))return {state:'unknown',ops};
 const base=torsion(f.feet),diff=f.request-base,sgn=diff>=0?'p':'m',target=Math.abs(diff);
 const lists=f.feet.map(a=>edges(a,f.mu,ops)),initial=lists.map(a=>greedy(a,'span',ops));
 let selected=initial,available=initial.reduce((s,a)=>s+value(a,sgn),0);
 // Preserve existing result if it already attains target; otherwise try a
 // direction-specific greedy matching, retaining baseline when not better.
 if(mode&&target>available+E){
  ops.fallbacks++;const g=lists.map(a=>greedy(a,sgn,ops)),v=g.reduce((s,a)=>s+value(a,sgn),0);
  if(v>available){selected=g;available=v;}
  // A complete maximum-weight matching within this disjoint-pair family.
  // This search is bounded by at most 8 vertices per foot and never asserts
  // impossibility outside the fixed-pressure pair family.
  if(mode===2&&target>available+E){
   ops.fallbacks++;const exact=lists.map((a,i)=>optimum(a,f.feet[i].length,sgn,ops)),v=exact.reduce((s,a)=>s+value(a,sgn),0);
   if(v>available){selected=exact;available=v;}
  }
 }
 const attained=Math.min(available,target),fraction=available>0?attained/available:0,sign=diff>=0?1:-1;
 const W=f.feet.map(a=>a.map(p=>({p:p.p.slice(),n:p.n,t:p.t.slice()})));
 for(let i=0;i<selected.length;i++)for(const e of selected[i]){
  let inc=mul(e.d,sign*fraction*(sign>0?e.plus:e.minus));
  W[i][e.j].t=add(W[i][e.j].t,inc);W[i][e.k].t=add(W[i][e.k].t,mul(inc,-1));
 }
 const applied=base+sign*attained,checkOut=check(f,W,applied);
 return {state:checkOut.ok?'witness':'invalid',ops,base,available,applied,residual:Math.abs(f.request-applied),witness:W,check:checkOut};
}
function rng(seed){return ()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296}}
function cases(spec){
 const r=rng(spec.seed),out=[];
 for(let i=0;i<(spec.count||100);i++){
  const family=spec.family||0,mu=.15+.66*r(),ang=r()*6.28,cs=Math.cos(ang),ss=Math.sin(ang),origin=[r()-.5,r()-.5],rot=v=>[cs*v[0]-ss*v[1],ss*v[0]+cs*v[1]];
  const feet=[0,1].map(k=>{
   const count=family?4+Math.floor(r()*5):8,center=[(k-.5)*.1,(k-.5)*.22],commonRadius=.2+.76*r(),commonAngle=r()*6.28;
   return Array.from({length:count},(_,j)=>{
    const theta=(j+r()*.25)/count*2*Math.PI,n=(i+k+j)%19===0?0:(18+95*r()),radius=.2+.78*r(),shearAngle=family?2*Math.PI*r():k*1.5+.6*r();
    const p=add(origin,rot(add(center,[Math.cos(theta)*(.09+.03*r()),Math.sin(theta)*(.035+.02*r())])));
    const common=spec.family!==2;const rr=common?commonRadius:radius,aa=common?commonAngle:shearAngle;
    const t=rot([Math.cos(aa)*mu*n*rr,Math.sin(aa)*mu*n*rr]);return {p,n,t};
   });
  });
  if(i%7===0) feet[i%2]=[];
  let request=torsion(feet)+(i%2?1:-1)*(i%5===0?0:5+45*r());
  let f={knownPressure:true,flat:true,feet,mu,request};
  if(i%89===88)f.flat=false;
  out.push(f);
 }
 return out;
}
function evaluate(profile,spec){
 let entries=0,unknown=0,bad=0,regression=0,better=0,attained=0,baselineAttained=0,totalResidual=0,baselineResidual=0,maxRegression=0,maxCone=0,maxForce=0,maxMoment=0,work=0,baselineWork=0,ops={edgeChecks:0,compares:0,edgeVisits:0,states:0,transitions:0,fallbacks:0};
 const addWork=q=>q.ops.edgeChecks+q.ops.compares+q.ops.edgeVisits+q.ops.states+q.ops.transitions;
 for(const f of cases(spec)){
  const b=solve(f,0),q=solve(f,profile.mode);work+=addWork(q);baselineWork+=addWork(b);
  for(const k in ops)ops[k]+=q.ops[k];
  if(q.state==='unknown'){unknown++;if(b.state!=='unknown')bad++;continue;}
  entries++;
  if(!q.check?.ok||!b.check?.ok||q.state!=='witness')bad++;
  if(q.residual>b.residual+1e-8){regression++;maxRegression=Math.max(maxRegression,q.residual-b.residual)}
  if(q.residual+1e-8<b.residual)better++;
  if(q.residual<1e-7)attained++;
  if(b.residual<1e-7)baselineAttained++;
  totalResidual+=q.residual;baselineResidual+=b.residual;maxCone=Math.max(maxCone,q.check.maxCone);maxForce=Math.max(maxForce,q.check.maxForce);maxMoment=Math.max(maxMoment,q.check.momentResidual);
 }
 // Physical loss: mean torque mismatch (Nm). Work is separate declared
 // arithmetic-operation proxy, not part of physical objective, not timing.
 return {ok:!bad&&!regression,loss:entries?totalResidual/entries:0,entries,unknown,bad,regression,better,attained,baselineAttained,totalResidual,baselineResidual,maxRegression,maxCone,maxForce,maxMoment,work,baselineWork,...ops};
}
module.exports={scope,cap,edges,greedy,optimum,value,torsion,check,solve,cases,evaluate};
