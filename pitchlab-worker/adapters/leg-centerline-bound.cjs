'use strict';
// Artificial, standalone geometry: no production constants or captured player data.
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const sub=(a,b)=>a.map((x,i)=>x-b[i]),add=(a,b)=>a.map((x,i)=>x+b[i]),mul=(a,s)=>a.map(x=>x*s);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a),clamp=x=>Math.max(0,Math.min(1,x));
const vec=a=>Array.isArray(a)&&a.length===3&&a.every(x=>Number.isFinite(x)&&Math.abs(x)<=20);
const segment=a=>Array.isArray(a)&&a.length===2&&a.every(vec);
const marginOK=m=>Number.isFinite(m)&&m>=0&&m<=2;
const eps=1e-8; // bounded-domain engineering slack. Not a directed-rounding proof.
function pointSegment(p,a,b){
 const u=sub(b,a),w=sub(p,a),n=dot(u,u);
 const t=n>0?clamp(dot(w,u)/n):0;
 return norm(sub(w,mul(u,t)));
}
// Constrained quadratic minimum. A minimum on the boundary lies on one of
// four edges; an interior minimum is the closest point of the two lines.
// Cross-product parameterization avoids cancellation of AC-B^2.
function distance(A,B){
 const [a,b]=A,[c,d]=B,u=sub(b,a),v=sub(d,c),w=sub(c,a),n=cross(u,v),nn=dot(n,n);
 let gap=Math.min(pointSegment(a,c,d),pointSegment(b,c,d),pointSegment(c,a,b),pointSegment(d,a,b));
 if(nn>0){
  const s=dot(cross(w,v),n)/nn,t=dot(cross(w,u),n)/nn;
  if(s>=0&&s<=1&&t>=0&&t<=1)gap=Math.min(gap,norm(sub(mul(u,s),add(w,mul(v,t)))));
 }
 return gap;
}
// Independent reference: the segment-pair difference is a parallelogram.
// Project the origin onto two triangles and test membership using edge signs.
function triangle(p,q,r){
 const z=[0,0,0],u=sub(q,p),v=sub(r,p),n=cross(u,v),n2=dot(n,n);
 let best=Math.min(pointSegment(z,p,q),pointSegment(z,q,r),pointSegment(z,r,p));
 if(n2>0){
  const x=mul(n,dot(n,p)/n2);
  const ss=[[p,q],[q,r],[r,p]].map(([a,b])=>dot(cross(sub(b,a),sub(x,a)),n));
  if(ss.every(a=>a>=0))best=Math.min(best,norm(x));
 }
 return best;
}
function oracle(A,B){
 const [a,b]=A,[c,d]=B,p=sub(a,c),q=sub(b,c),r=sub(b,d),s=sub(a,d);
 return Math.min(triangle(p,q,r),triangle(p,r,s));
}
function lowerBox(A,B){
 let v=0;
 for(let i=0;i<3;i++){
  let e=Math.max(0,Math.min(...B.map(x=>x[i]))-Math.max(...A.map(x=>x[i])),Math.min(...A.map(x=>x[i]))-Math.max(...B.map(x=>x[i])));
  v+=e*e;
 }
 return Math.sqrt(v);
}
const status=(d,m)=>d<m-eps?'violation':d>m+eps?'clear':'unknown';
function classify(A,B,m,mode=0){
 if(!segment(A)||!segment(B)||!marginOK(m))return {state:'unknown',reason:'unsupported',box:0,exact:0};
 if(mode&&lowerBox(A,B)>m+eps)return {state:'clear',reason:'aabb-lower-bound',box:1,exact:0};
 const d=distance(A,B);
 return {state:status(d,m),reason:'quadratic',box:mode?1:0,exact:1,d};
}
const segs=leg=>[[leg[0],leg[1]],[leg[1],leg[2]]];
function pose(p,mode=0){
 if(!p||!Array.isArray(p.legs)||p.legs.length!==2||!p.legs.every(a=>Array.isArray(a)&&a.length===3&&a.every(vec))||!marginOK(p.margin))return {states:['unknown'],state:'unknown',box:0,exact:0};
 const pairs=segs(p.legs[0]).flatMap(a=>segs(p.legs[1]).map(b=>classify(a,b,p.margin,mode)));
 const states=pairs.map(x=>x.state),state=states.includes('violation')?'violation':states.includes('unknown')?'unknown':'clear';
 return {states,state,box:pairs.reduce((s,x)=>s+x.box,0),exact:pairs.reduce((s,x)=>s+x.exact,0)};
}
// Optional continuous certificate for one pair with supplied synchronous
// endpoint chords. errA/B are proven max Euclidean endpoint deviations
// (both endpoints of each segment) at all times; no inference from samples.
// Subdivide normalized time. A midpoint violation must survive both errors;
// clear at all times requires conservative distance minus motion and error.
function interval(A0,A1,B0,B1,m,errA,errB,maxDepth=9){
 if(![A0,A1,B0,B1].every(segment)||!marginOK(m)||![errA,errB].every(x=>Number.isFinite(x)&&x>=0&&x<=1)||!Number.isInteger(maxDepth)||maxDepth<0||maxDepth>14)return {state:'unknown',exact:0,box:0};
 const e=errA+errB,L=Math.max(...A1.map((p,i)=>norm(sub(p,A0[i]))))+Math.max(...B1.map((p,i)=>norm(sub(p,B0[i]))));
 const at=(X,Y,t)=>X.map((p,i)=>add(p,mul(sub(Y[i],p),t)));
 let exact=0,box=0;
 function rec(lo,hi,dep){
  const a=at(A0,A1,lo),b=at(A0,A1,hi),c=at(B0,B1,lo),d=at(B0,B1,hi);
  box++;if(lowerBox(a.concat(b),c.concat(d))>m+e+eps)return 'clear';
  const mid=(lo+hi)/2,g=distance(at(A0,A1,mid),at(B0,B1,mid));exact++;
  if(g+e<m-eps)return 'violation';
  if(g-e-L*(hi-lo)/2>m+eps)return 'clear';
  if(dep===maxDepth)return 'unknown';
  const l=rec(lo,mid,dep+1);if(l==='violation')return l;
  const r=rec(mid,hi,dep+1);return r==='violation'?r:l==='clear'&&r==='clear'?'clear':'unknown';
 }
 return {state:rec(0,1,0),exact,box};
}
function rng(seed){return ()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296};}
function make(f){
 const rand=rng(f.seed),rows=[];
 const test=f.family===1,turn=(p,az,el)=>{const x=p[0]*Math.cos(az)-p[1]*Math.sin(az),y=p[0]*Math.sin(az)+p[1]*Math.cos(az);return [x*Math.cos(el)-p[2]*Math.sin(el),y,x*Math.sin(el)+p[2]*Math.cos(el)];};
 for(let i=0;i<36;i++){
  const sign=i%2?1:-1,m=.028+rand()*.11,az=rand()*6.28,el=(rand()-.5)*(test?2.7:1.9),o=[(rand()-.5)*10,(rand()-.5)*10,(rand()-.5)*3];
  const L=[[0,.14,.8],[.08,.16,.41],[.02,.2,0]],R0=[[0,-.14,.8],[.10,-.14,.39],[.025,-.19,0]];
  const R1=i%4===0?[[0,-.11,.8],[.05,.2,.40],[.04,.32,.1]]:i%4===1?[[0,-.15,.8],[.16,-.32,.37],[.35,-.38,.02]]:i%4===2?[[0,-.12,.8],[.02,-.09,.44],[.02,-.08,.1]]:[[0,-.20,.8],[-.06,-.24,.45],[-.1,-.36,.04]];
  for(let k=0;k<8;k++){
   const t=test?(k/7)**1.4:k/7,transform=p=>add(o,turn(test?[p[0]*1.18+.07*p[2],sign*p[1]*.84,p[2]*.91]:[p[0],sign*p[1],p[2]],az,el));
   const right=R0.map((p,j)=>p.map((x,d)=>x+(R1[j][d]-x)*t));
   const left=L.map((p,j)=>p.map((x,d)=>x+(rand()-.5)*.035));
   rows.push({legs:[left.map(transform),right.map(transform)],margin:m});
  }
 }
 // Equality, nearly parallel, zero length and malformed input.
 rows.push({legs:[[[0,0,0],[0,0,1],[0,0,2]],[[.05,0,0],[.05,0,1],[.05,0,2]]],margin:.05});
 rows.push({legs:[[[0,0,0],[0,0,0],[0,0,0]],[[.045,0,0],[.045,0,0],[.045,0,1]]],margin:.05});
 rows.push({legs:[[[0,0,0],[0,0,1],[0,0,2]],[[.05-1e-6,0,0],[.05+1e-6,0,1],[.05,0,2]]],margin:.05});
 rows.push({legs:[[[0,0,0],[0,0,1],[0,0,2]],[[.05+1e-6,0,0],[.05+2e-6,0,1],[.05+3e-6,0,2]]],margin:.05});
 rows.push({legs:[],margin:.05});
 return rows;
}
function evaluate(profile,f){
 let exact=0,box=0,baselineExact=0,mismatch=0,oracleMismatch=0,falseClear=0,falseViolation=0,rejected=0,unknown=0,clear=0,checks=0,maxDistanceError=0,rows=make(f);
 for(const p of rows){
  const a=pose(p,0),b=pose(p,profile.mode);exact+=b.exact;box+=b.box;baselineExact+=a.exact;
  mismatch+=Number(JSON.stringify(a.states)!==JSON.stringify(b.states));falseClear+=Number(b.state==='clear'&&a.state!=='clear');falseViolation+=Number(b.state==='violation'&&a.state!=='violation');
  rejected+=Number(b.state==='violation');unknown+=Number(b.state==='unknown');clear+=Number(b.state==='clear');
  if(p.legs.length===2)for(const A of segs(p.legs[0]))for(const B of segs(p.legs[1])){
   const x=distance(A,B),y=oracle(A,B);maxDistanceError=Math.max(maxDistanceError,Math.abs(x-y));checks++;oracleMismatch+=Number(status(x,p.margin)!==status(y,p.margin));
  }
 }
 // Illustrative arithmetic proxy: box 12 ops-unit, exact 120. Report raw
 // counts independently; common setup and oracle checking excluded.
 const work=120*exact+12*box,baseWork=120*baselineExact;
 return {ok:mismatch===0&&oracleMismatch===0&&falseClear===0&&falseViolation===0&&maxDistanceError<1e-7,loss:work/baseWork,work,baseWork,exact,box,baselineExact,mismatch,oracleMismatch,falseClear,falseViolation,rejected,unknown,clear,checks,maxDistanceError,rows:rows.length};
}
module.exports={distance,oracle,lowerBox,classify,pose,interval,make,evaluate};
