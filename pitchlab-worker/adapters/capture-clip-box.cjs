'use strict';
// Independent artificial P07/P09 planar support-wrench problem.
// No game source, private data, player-specific dimensions or human calibration.
const EPS=1e-9;
const cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1],sub=(a,b)=>[a[0]-b[0],a[1]-b[1]],d2=(a,b)=>(a[0]-b[0])**2+(a[1]-b[1])**2;
const vec=x=>Array.isArray(x)&&x.length===2&&x.every(v=>Number.isFinite(v)&&Math.abs(v)<=16);
function same(a,b){
 if(Object.is(a,b))return true;
 if(!a||!b||typeof a!=='object'||typeof b!=='object'||Array.isArray(a)!==Array.isArray(b))return false;
 const ka=Object.keys(a),kb=Object.keys(b);return ka.length===kb.length&&ka.every((k,i)=>k===kb[i]&&same(a[k],b[k]));
}
const nwork=()=>({constraints:0,boxScans:0,boxVertices:0,cornerChecks:0,skips:0,clipCalls:0,vertexEvals:0,intersections:0,skipAuditVertices:0,skipAuditViolations:0,invalid:0,projectionChecks:0});
function hull(rows,geom){
 const ps=[...rows].sort((a,b)=>{if(geom)geom.sort++;return a[0]-b[0]||a[1]-b[1];});
 const chain=ps=>{const h=[];for(const p of ps){while(h.length>=2&&(geom&&(geom.cross++),cross(h.at(-2),h.at(-1),p)<=1e-12))h.pop();h.push(p);}return h;};
 return chain(ps).slice(0,-1).concat(chain(ps.slice().reverse()).slice(0,-1));
}
function valid(f,prepared,geom){
 return f&&Array.isArray(f.feet)&&f.feet.length===2&&(prepared||f.feet.every(P=>Array.isArray(P)&&P.length>=3&&P.length<=12&&P.every(vec)&&hull(P,geom).length>=3))&&vec(f.p)&&vec(f.v)&&vec(f.drag)&&vec(f.wanted)&&
 [f.z,f.zv,f.N,f.m,f.g,f.dz,f.cap,f.dt,f.lo,f.hi,f.margin].every(Number.isFinite)&&
 f.z>=.35&&f.z<=2&&Math.abs(f.zv)<=5&&f.N>=30&&f.N<=2500&&f.m>=30&&f.m<=180&&f.g>=8&&f.g<=12&&Math.abs(f.dz)<=40&&f.cap>=0&&f.cap<=3000&&f.dt>=.001&&f.dt<=.02&&f.lo>=0&&f.hi<=1&&f.lo<=f.hi&&f.margin>=0&&f.margin<=.03;
}
function clip(poly,fn,w){
 w.clipCalls++;
 const vals=poly.map(p=>{w.vertexEvals++;return fn(p);});
 const out=[];
 for(let i=0;i<poly.length;i++){
  const a=poly[i],b=poly[(i+1)%poly.length],A=vals[i],B=vals[(i+1)%poly.length];
  if(A>=0)out.push(a);
  if((A>=0)!==(B>=0)){
   const t=A/(A-B);
   out.push(a.map((x,k)=>x+(b[k]-x)*t));w.intersections++;
  }
 }
 return out;
}
// Rebuild from the actual rounded vertices after each non-skipped pass.
// This avoids assuming interpolation roundoff stays in the previous box.
function bounds(poly,w){
 w.boxScans++;w.boxVertices+=poly.length;
 let xmin=Infinity,xmax=-Infinity,ymin=Infinity,ymax=-Infinity;
 for(const p of poly){xmin=Math.min(xmin,p[0]);xmax=Math.max(xmax,p[0]);ymin=Math.min(ymin,p[1]);ymax=Math.max(ymax,p[1]);}
 return [xmin,xmax,ymin,ymax];
}
function planes(f,prepared,geom){
 const all=prepared?prepared.all:hull(f.feet.flat(),geom);
 if(all.length<3)return [];
 const nextZ=f.z+f.zv*f.dt+.5*(f.N/f.m-f.g+f.dz/f.m)*f.dt*f.dt;
 const tau=Math.sqrt(Math.max(.35,nextZ)/f.g);
 const out=[];
 for(let i=0;i<all.length;i++){
  const a=all[i],b=all[(i+1)%all.length],e=prepared?prepared.edges[i].e:sub(b,a),L=prepared?prepared.edges[i].L:Math.hypot(...e);if(geom&&!prepared)geom.lengths++;
  if(L<1e-12)continue;
  for(const [k,h] of [[.5*f.dt*f.dt,f.dt],[.5*f.dt*f.dt+tau*f.dt,f.dt+tau]]){
   const fn=c=>cross(a,b,[0,1].map(i=>f.p[i]+f.v[i]*h+k*((f.p[i]-c[i])*f.N/f.z+f.drag[i])/f.m))-f.margin*L;
   out.push({dx:e[0],dy:e[1],fn});
  }
 }
 return out;
}
function weighted(f,geom){
 const rows=[];
 for(const w of [f.lo,f.hi])for(const a of f.feet[0])for(const b of f.feet[1])rows.push([w*a[0]+(1-w)*b[0],w*a[1]+(1-w)*b[1],w]);
 return hull(rows,geom);
}
function project(poly,f,w){
 if(poly.length<3)return null;
 const radius=f.z*f.cap/f.N,wanted=f.wanted,center=f.p;
 let best=null,cost=Infinity;
 const inside=x=>poly.every((a,i)=>cross(a,poly[(i+1)%poly.length],x)>=-1e-10);
 function submit(p){w.projectionChecks++;if(!inside(p)||d2(p,center)>radius*radius+1e-10)return;const d=d2(p,wanted);if(d<cost){best=p;cost=d;}}
 submit(wanted);
 if(cost!==0){
  const l=Math.sqrt(d2(wanted,center));
  if(l>radius&&l>0)submit([center[0]+(wanted[0]-center[0])*radius/l,center[1]+(wanted[1]-center[1])*radius/l]);
  for(let i=0;i<poly.length;i++){
   const a=poly[i],b=poly[(i+1)%poly.length],e=sub(b,a),A=dot(e,e);
   if(A<1e-20)continue;
   const m=sub(a,center),B=dot(m,e),C=dot(m,m)-radius*radius,disc=B*B-A*C;
   if(disc<0)continue;
   const lo=Math.max(0,(-B-Math.sqrt(disc))/A),hi=Math.min(1,(-B+Math.sqrt(disc))/A);
   if(lo>hi)continue;
   const t=Math.min(hi,Math.max(lo,dot(sub(wanted,a),e)/A));
   submit(a.map((x,k)=>x+(b[k]-x)*t));
  }
 }
 if(!best)return null;
 let share=best[2];
 if(share===undefined){
  const a=poly[0];
  for(let i=1;i<poly.length-1;i++){
   const b=poly[i],c=poly[i+1],den=cross(a,b,c);if(den<1e-14)continue;
   const u=cross(a,b,best)/den,v=cross(a,best,c)/den;
   if(u>=-1e-7&&v>=-1e-7&&u+v<=1+1e-7){share=a[2]*(1-u-v)+b[2]*v+c[2]*u;break;}
  }
 }
 if(share===undefined||!Number.isFinite(share))return null;
 share=Math.max(f.lo,Math.min(f.hi,share));
 return {cop:best.slice(0,2),share,force:best.slice(0,2).map((c,i)=>(center[i]-c)*f.N/f.z)};
}
function solve(f,mode=0,audit=false,preparedToken,geom){
 const w=nwork(),prepared=resolveGeometry(f,preparedToken,geom);
 if(!valid(f,prepared,geom)){w.invalid++;return {result:{state:'unknown',reason:'invalid'},w};}
 const init=weighted(f,geom),P=planes(f,prepared,geom);
 if(init.length<3||!P.length)return {result:{state:'unknown',reason:'degenerate'},w};
 let poly=init,box=null;
 for(const p of P){
  if(!poly.length)break;
  w.constraints++;
  if(mode){
   if(!box)box=bounds(poly,w);
   // cross is decreasing in c_y for dx>=0, increasing in c_x
   // for dy>=0. This uses identical floating operation ordering as each
   // original vertex test, not a newly rounded affine coefficient.
   const corner=[p.dy>=0?box[0]:box[1],p.dx>=0?box[3]:box[2]];
   const minValue=p.fn(corner);w.cornerChecks++;
   // Absolute + coordinate-scaled numerical engineering slack. Ambiguous
   // or nonfinite values retain the exact original clipping operation.
   if(Number.isFinite(minValue)&&minValue>EPS*(1+Math.max(...box.map(Math.abs),Math.abs(p.dx),Math.abs(p.dy)))){
    if(audit)for(const v of poly){w.skipAuditVertices++;if(!(p.fn(v)>=0))w.skipAuditViolations++;}
    w.skips++;continue;
   }
  }
  poly=clip(poly,p.fn,w);box=null;
 }
 const result=project(poly,f,w);
 // Never return a fallback force as a passing support/capture witness.
 if(!result)return {result:{state:'unknown',reason:poly.length<3?'capture-empty-or-degenerate':'project-no-witness',vertices:poly},w};
 return {result:{state:'witness',vertices:poly,...result},w};
}
// Independent check of projected feasible result: direct forward integration
// using force, convex weighted-patch support inequalities, and capture.
function verify(f,r,preparedToken,geom){
 if(r.state!=='witness')return {ok:true,residual:0};
 const prepared=resolveGeometry(f,preparedToken,geom),{cop,share,force}=r,all=prepared?prepared.all:hull(f.feet.flat(),geom),guard=[];
 let res=0;
 guard.push(share>=f.lo-1e-10&&share<=f.hi+1e-10,Math.hypot(...force)<=f.cap+1e-5);
 for(let i=0;i<2;i++)res=Math.max(res,Math.abs(cop[i]-(f.p[i]-force[i]*f.z/f.N)));
 const a=force.map((F,i)=>(F+f.drag[i])/f.m),p=f.p.map((x,i)=>x+f.v[i]*f.dt+.5*a[i]*f.dt**2),v=f.v.map((x,i)=>x+a[i]*f.dt);
 const z=f.z+f.zv*f.dt+.5*(f.N/f.m-f.g+f.dz/f.m)*f.dt**2,tau=Math.sqrt(Math.max(.35,z)/f.g),cap=p.map((x,i)=>x+tau*v[i]);
 for(let i=0;i<all.length;i++){const A=all[i],B=all[(i+1)%all.length],L=prepared?prepared.edges[i].L:Math.hypot(...sub(B,A));if(geom&&!prepared)geom.lengths++;guard.push(cross(A,B,p)>=f.margin*L-2e-9,cross(A,B,cap)>=f.margin*L-2e-9);}
 // union of actual outward face normals suffices for Minkowski sum.
 for(const [j,P] of f.feet.entries()){
  const H=prepared?prepared.parts[j]:hull(P,geom);for(let i=0;i<H.length;i++){const e=sub(H[(i+1)%H.length],H[i]),n=[e[1],-e[0]],h=prepared?prepared.faceMax[j][i]:f.feet.map(Q=>Math.max(...Q.map(q=>{if(geom)geom.dot++;return dot(q,n)})));
   guard.push(dot(cop,n)<=share*h[0]+(1-share)*h[1]+3e-9);
  }
 }
 return {ok:guard.every(Boolean)&&res<1e-9,residual:res};
}
// Prepare only immutable, position-independent geometry. The token carries
// no loads, forces, CoM/capture margins, certification, or solver decisions.
// Ordered exact feet values are compared on EVERY use, including the verifier.
// A substituted, stale, nonfinite, reordered or malformed token falls back.
const preparedGeometry=new WeakMap();
function prepareGeometry(feet,geom){
 if(!Array.isArray(feet)||feet.length!==2||!feet.every(P=>Array.isArray(P)&&P.length>=3&&P.length<=12&&P.every(vec)))return null;
 const snapshot=feet.map(P=>P.map(x=>x.slice()));
 const parts=snapshot.map(P=>hull(P,geom)),all=hull(snapshot.flat(),geom);
 if(parts.some(P=>P.length<3)||all.length<3)return null;
 const edges=all.map((a,i)=>{
  const e=sub(all[(i+1)%all.length],a);if(geom)geom.lengths++;
  return {e,L:Math.hypot(...e)};
 });
 const faceMax=parts.map(H=>H.map((a,i)=>{
  const e=sub(H[(i+1)%H.length],a),n=[e[1],-e[0]];
  return snapshot.map(Q=>Math.max(...Q.map(q=>{if(geom)geom.dot++;return dot(q,n)})));
 }));
 const token={};preparedGeometry.set(token,{snapshot,parts,all,edges,faceMax});
 return Object.freeze(token);
}
function resolveGeometry(f,token,geom){
 const saved=token&&preparedGeometry.get(token);
 if(!saved||!f||!Array.isArray(f.feet)||f.feet.length!==2)return null;
 const equal=saved.snapshot.every((P,j)=>{
  const Q=f.feet[j];
  return Array.isArray(Q)&&P.length===Q.length&&P.every((p,i)=>{
   const q=Q[i];
   return Array.isArray(q)&&q.length===2&&p.every((v,k)=>{
    if(geom)geom.equals++;
    return Object.is(v,q[k]);
   });
  });
 });
 if(geom)geom[equal?'hits':'misses']++;
 return equal?saved:null;
}
function geometryWork(){return {sort:0,cross:0,lengths:0,dot:0,equals:0,hits:0,misses:0};}
const rng=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
function make(rec){
 const r=rng(rec.seed),n=96+(rec.family?rec.index%25:0),theta=(r()-.5)*6.2,c=Math.cos(theta),s=Math.sin(theta),tx=(r()-.5)*(rec.family?20:5),ty=(r()-.5)*(rec.family?18:5);
 const R=([x,y])=>[tx+c*x-s*y,ty+s*x+c*y],D=([x,y])=>[c*x-s*y,s*x+c*y],clock=rec.family?[.0015,.003,.005,.008][rec.index%4]:1/480;
 const tests=[];
 for(let i=0;i<n;i++){
  const type=(i+rec.index)%12,feet=[];
  for(let j=0;j<2;j++){
   const t=theta*.23+(j===0?.2:-.13),cx=(j===0?-.13:.13)+(r()-.5)*.03,cy=(r()-.5)*.10,A=.07+r()*.05,B=.025+r()*.035,k=(rec.index+j)%4+4;
   feet.push(Array.from({length:k},(_,l)=>{const phi=2*Math.PI*l/k,dx=A*Math.cos(phi),dy=B*Math.sin(phi);return R([cx+Math.cos(t)*dx-Math.sin(t)*dy,cy+Math.sin(t)*dx+Math.cos(t)*dy]);}));
  }
  const z=.58+r()*.68,m=55+r()*40,N=m*(7+r()*6),g=9.81,mag=type===0?.012:type===1?.03:type<=4?.12:type<=6?.5:type===7?.85:type===8?.07:type===9?.1:type===10?.02:.04,ang=r()*Math.PI*2;
  const p=R([(r()-.5)*.10,(r()-.5)*.035]),v=D([mag*Math.cos(ang),mag*Math.sin(ang)]),drag=D([-.001*mag*Math.cos(ang),-.001*mag*Math.sin(ang)]),share=.05+.9*r(),dshare=.003+r()*.05;
  const f={feet,p,v,z,zv:(r()-.5)*.35,N,m,g,drag,dz:(r()-.5)*.05,cap:N*(.08+r()*.6),dt:clock,lo:Math.max(0,share-dshare),hi:Math.min(1,share+dshare),margin:(type===10?.008:.001),wanted:R([(r()-.5)*.28,(r()-.5)*.13])};
  // Explicit edge-near / invalid controls. Set reference velocity to
  // land close to a face in the unaccelerated capture expression.
  if(type===8||type===9){
   const a=hull(feet.flat())[0],b=hull(feet.flat())[1],e=sub(b,a),l=Math.hypot(...e),n=[-e[1]/l,e[0]/l],mid=a.map((x,k)=>(x+b[k])*.5+n[k]*(f.margin+(type===8?1e-10:-1e-10)));
   const h=f.dt+Math.sqrt(Math.max(.35,z+f.zv*f.dt+.5*(N/m-g+f.dz/m)*f.dt*f.dt)/g);
   f.v=mid.map((x,k)=>(x-p[k])/h);
  }
  if(type===11&&i%5===0)f.N=0;
  tests.push(f);
 }
 return tests;
}
function run(rec,mode,audit=true){
 const tests=make(rec),total=nwork();let mismatch=0,falsePass=0,falseReject=0,guardError=0,referenceGuardError=0,referenceEvals=0,residual=0,unknown=0,witness=0;
 for(const f of tests){
  const baseline=solve(f,0),cand=mode?solve(f,mode,audit):baseline;
  referenceEvals+=baseline.w.vertexEvals;
  for(const k of Object.keys(total))total[k]+=cand.w[k];
  const a=baseline.result,b=cand.result,va=verify(f,a),vb=verify(f,b);
  mismatch+=+!same(a,b);falsePass+=+(a.state!=='witness'&&b.state==='witness');falseReject+=+(a.state==='witness'&&b.state!=='witness');
  guardError+=+!vb.ok;referenceGuardError+=+!va.ok;residual=Math.max(residual,vb.residual);
  unknown+=+(b.state==='unknown');witness+=+(b.state==='witness');
 }
 const ok=!mismatch&&!falsePass&&!falseReject&&!guardError&&!referenceGuardError&&!total.skipAuditViolations&&referenceEvals>0;
 return {ok,loss:referenceEvals>0?(total.vertexEvals+total.cornerChecks)/referenceEvals:1,conditions:tests.length,witness,unknown,mismatch,falsePass,falseReject,guardError,referenceGuardError,residual,referenceEvals,...total};
}
function evaluate(profile,fixture){if(profile.mode!==0&&profile.mode!==1)return {ok:false,loss:1};return run(fixture,profile.mode,true);}
module.exports={solve,verify,make,run,evaluate,prepareGeometry,geometryWork};
