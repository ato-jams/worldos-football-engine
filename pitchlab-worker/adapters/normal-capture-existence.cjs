'use strict';
// Artificial fixed-contact one-tick normal-load candidate benchmark.
// No production code/data, dimensions, calibration or human measurements.
// Public existing planar solver is retained as the full witness oracle.
const {solve,verify}=require('./capture-clip-box.cjs');
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
const cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
function hull(rows){
 const ps=[...rows].sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
 const half=arr=>{const h=[];for(const p of arr){while(h.length>=2&&cross(h.at(-2),h.at(-1),p)<=1e-12)h.pop();h.push(p)}return h;};
 return half(ps).slice(0,-1).concat(half(ps.slice().reverse()).slice(0,-1));
}
const validVec=p=>Array.isArray(p)&&p.length===2&&p.every(v=>Number.isFinite(v)&&Math.abs(v)<=12);
function geometry(f){
 if(!f||!Array.isArray(f.feet)||f.feet.length!==2||!f.feet.every(P=>Array.isArray(P)&&P.length>=3&&P.length<=12&&P.every(validVec)&&hull(P).length>=3))return null;
 const H=hull(f.feet.flat()),g=[];
 if(H.length<3)return null;
 for(let i=0;i<H.length;i++){
  const A=H[i],B=H[(i+1)%H.length],dx=B[0]-A[0],dy=B[1]-A[1],L=Math.hypot(dx,dy);
  if(L<1e-8)return null;
  const n=[dy/L,-dx/L],b=dot(n,A),ext=f.feet.map(P=>P.reduce((m,p)=>Math.max(m,dot(n,p)),-Infinity));
  g.push({n,b,ext});
 }
 return g;
}
function valid(f){
 return f&&Array.isArray(f.loadCaps)&&f.loadCaps.length===2&&[f.p,f.v,f.drag,f.request].every(validVec)&&[f.z,f.zv,f.dz,f.m,f.g,f.dt,f.mu,f.actuator,f.share,f.shareRate,f.margin,f.zLo,f.zHi,f.vzCap,...(f.loadCaps??[])].every(Number.isFinite)&&
 f.z>=.35&&f.z<=2&&Math.abs(f.zv)<=2&&Math.abs(f.dz)<=50&&f.m>=30&&f.m<=180&&f.g>=8&&f.g<=12&&f.dt>=.001&&f.dt<=.02&&f.mu>=0&&f.mu<=2&&f.actuator>=0&&f.actuator<=3000&&
 f.share>=0&&f.share<=1&&f.shareRate>=0&&f.shareRate<=10&&f.margin>=0&&f.margin<=.03&&f.zLo>=.35&&f.zLo<=f.zHi&&f.zHi<=2&&f.vzCap>=0&&f.vzCap<=4&&Array.isArray(f.loadCaps)&&f.loadCaps.length===2&&f.loadCaps.every(x=>x>=0&&x<=3000);
}
function normalInputs(f,N){
 if(!Number.isFinite(N)||N<30||N>2500)return null;
 const az=N/f.m-f.g+f.dz/f.m,zNext=f.z+f.zv*f.dt+.5*az*f.dt*f.dt,vzNext=f.zv+az*f.dt;
 if(zNext<f.zLo||zNext>f.zHi||Math.abs(vzNext)>f.vzCap)return {blocked:'vertical'};
 const lo=Math.max(0,f.share-f.shareRate*f.dt,1-f.loadCaps[1]/N),hi=Math.min(1,f.share+f.shareRate*f.dt,f.loadCaps[0]/N);
 if(lo>hi)return {blocked:'load'};
 const cap=Math.min(f.actuator,f.mu*N),tau=Math.sqrt(Math.max(.35,zNext)/f.g);
 // request is a horizontal force density in N/kg (artificial bounded input).
 const wanted=f.p.map((x,i)=>x-f.z*(f.m*f.request[i])/N);
 if(!wanted.every(v=>Math.abs(v)<=16))return null;
 return {N,az,zNext,vzNext,lo,hi,cap,tau,wanted};
}
// A one-face necessary condition: projected CoP has an upper bound,
// and horizontal force along its unit normal cannot be less than -cap.
// Intersect those lower force bounds, insert in the actual affine update.
// Only strict violations with positive engineering slack may reject. No
// passing face bound or finite candidate scan is a certificate of safety.
function impossible(f,k,G,w){
 for(const {n,b,ext:[a,c]} of G){
  w.faceChecks++;
  const copMax=Math.max(k.lo*a+(1-k.lo)*c,k.hi*a+(1-k.hi)*c),p=dot(n,f.p),v=dot(n,f.v),drag=dot(n,f.drag);
  const fromPressure=(p-copMax)*k.N/f.z;
  if(fromPressure>k.cap+1e-4*(1+Math.abs(fromPressure)+k.cap))return 'force-disk';
  const aMin=(Math.max(fromPressure,-k.cap)+drag)/f.m,dt=f.dt,coef=.5*dt*dt;
  const pLow=p+v*dt+coef*aMin,cpLow=p+v*(dt+k.tau)+(coef+k.tau*dt)*aMin;
  const slack=1e-6*(1+Math.abs(p)+Math.abs(v)+Math.abs(b)+Math.abs(copMax));
  if(pLow>b-f.margin+slack)return 'com';
  if(cpLow>b-f.margin+slack)return 'capture';
 }
 return null;
}
function input(f,k){return {...f,N:k.N,lo:k.lo,hi:k.hi,cap:k.cap,wanted:k.wanted};}
const counters=()=>({normals:0,blockedVertical:0,blockedLoad:0,invalid:0,faceReject:0,forceReject:0,comReject:0,captureReject:0,faceChecks:0,solves:0,weightedRows:0,clipVertices:0,cornerChecks:0,projectionChecks:0,witnesses:0,unknown:0,guardErrors:0});
function safeSame(a,b){if(Object.is(a,b))return true;if(!a||!b||typeof a!=='object'||typeof b!=='object'||Array.isArray(a)!==Array.isArray(b))return false;const k=Object.keys(a),l=Object.keys(b);return k.length===l.length&&k.every((v,i)=>v===l[i]&&safeSame(a[v],b[v]));}
function verifyWitness(f,k,result){
 if(!result||!verify(input(f,k),result).ok)return false;
 const Fz=[k.N*result.share,k.N*(1-result.share)],N=k.N;
 const z=f.z+f.zv*f.dt+.5*(N/f.m-f.g+f.dz/f.m)*f.dt*f.dt,vz=f.zv+(N/f.m-f.g+f.dz/f.m)*f.dt;
 return Math.abs(Fz[0]+Fz[1]-N)<=1e-7&&
 Math.abs(result.share-f.share)<=f.shareRate*f.dt+1e-9&&
 Fz.every((x,i)=>x>=-1e-8&&x<=f.loadCaps[i]+1e-7)&&
 Math.hypot(...result.force)<=Math.min(f.actuator,f.mu*N)+1e-5&&
 z>=f.zLo&&z<=f.zHi&&Math.abs(vz)<=f.vzCap;
}
function scan(f,mode){
 const w=counters(),results=[],G=valid(f)?geometry(f):null;
 if(!G||!Array.isArray(f.normals)||!f.normals.length||f.normals.length>32)return {results:[],w:{...w,invalid:1},selected:null};
 for(let i=0;i<f.normals.length;i++){
  const N=f.normals[i],k=normalInputs(f,N);w.normals++;
  if(!k){w.invalid++;results.push(null);continue;}
  if(k.blocked){w[k.blocked==='vertical'?'blockedVertical':'blockedLoad']++;results.push(null);continue;}
  if(mode){
   const reason=impossible(f,k,G,w);
   if(reason){w.faceReject++;w[reason==='force-disk'?'forceReject':reason+'Reject']++;results.push(null);continue;}
  }
  const r=solve(input(f,k),1);w.solves++;w.weightedRows+=2*f.feet[0].length*f.feet[1].length;
  w.clipVertices+=r.w.vertexEvals;w.cornerChecks+=r.w.cornerChecks;w.projectionChecks+=r.w.projectionChecks;
  if(r.result.state!=='witness'){w.unknown++;results.push(null);continue;}
  if(!verifyWitness(f,k,r.result)){w.guardErrors++;w.unknown++;results.push(null);continue;}
  w.witnesses++;
  // Deterministic finite candidate result, ordered normal preference.
  results.push({index:i,N,normalAccel:k.az,nextHeight:k.zNext,nextVz:k.vzNext,force:r.result.force,cop:r.result.cop,share:r.result.share});
 }
 return {results,w,selected:results.find(r=>r!==null)??null};
}
const rng=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
function make(rec){
 const r=rng(rec.seed),result=[],R=(theta,[x,y])=>[Math.cos(theta)*x-Math.sin(theta)*y,Math.sin(theta)*x+Math.cos(theta)*y];
 for(let i=0,n=32+(rec.family?rec.index%13:0);i<n;i++){
  const type=(i+rec.index)%12,angle=r()*6.28,translation=[(r()-.5)*(rec.family?13:3),(r()-.5)*(rec.family?11:3)],P=xy=>R(angle,xy).map((x,k)=>x+translation[k]),D=xy=>R(angle,xy),feet=[];
  for(let j=0;j<2;j++){
   const M=4+((i+j+rec.index)%4),a=.05+.05*r(),b=.025+.04*r(),theta=(r()-.5)*1.2,x=(j?1:-1)*(.07+.09*r()),y=(r()-.5)*.10;
   feet.push(Array.from({length:M},(_,k)=>R(theta,[a*Math.cos(k/M*6.283185307179586),b*Math.sin(k/M*6.283185307179586)]).map((v,k)=>v+(k?y:x))).map(P));
  }
  const dt=(rec.family?[.001,.0035,.006,.013][i%4]:[.0025,.005,.01][i%3]),m=45+65*r(),g=8.9+2*r(),z=.50+.75*r(),zv=type===4?.005:((r()-.5)*.18),dir=r()*6.28;
  const mag=type<3?.025+.07*r():type===3?.13:type===4?.06:type<=7?.35+.60*r():type===8?.12:type===9?.06:type===10?.22:.09;
  const p=P([(r()-.5)*.08,(r()-.5)*.10]),v=D([mag*Math.cos(dir),mag*Math.sin(dir)]),share=.12+.76*r(),loadCaps=[m*g*(.6+.55*r()),m*g*(.6+.55*r())];
  const f={feet,p,v,z,zv,m,g,dt,dz:(r()-.5)*8,drag:D([(r()-.5)*4,(r()-.5)*4]),request:D([(r()-.5)*3.6,(r()-.5)*3.6]),mu:type===8?.025:(.24+.5*r()),actuator:m*(type===8?.10:4+r()*3),share,shareRate:1+r()*4,margin:type===11?.006:.001,zLo:.35,zHi:type===4?z+.00005:Math.min(1.9,z+.03+.08*r()),vzCap:.05+.45*r(),loadCaps};
  // Independent arbitrary finite normal accelerations in decreasing
  // preference order. This is a bounded model grid, not a human limit.
  f.normals=(rec.family?[0,-1.8,1.1,-3.2,3.4,-5,5.7,-7,8]:[0,-1.2,1.2,-2.8,2.8,-4.4,4.4]).map(a=>m*(g+a)-f.dz);
  if(type===9||type===10){
   const edge=geometry(f)[(i+3)%geometry(f).length],k=normalInputs({...f,zHi:1.9,vzCap:4,loadCaps:[2500,2500]},f.normals[0]);
   const cpTarget=edge.b-f.margin+(type===9?1e-10:-1e-10);
   const projected=(cpTarget-dot(edge.n,p))/(dt+k.tau);
   f.v=edge.n.map(x=>x*projected);
  }
  if(type===11&&i%3===0)f.normals.push(0,Infinity);
  result.push(f);
 }
 return result;
}
function evaluate(profile,recipe){
 if(profile.mode!==0&&profile.mode!==1)return {ok:false,loss:1};
 const rows=make(recipe),w=counters(),b=counters();let mismatch=0,falsePass=0,falseReject=0,selectionMismatch=0,exists=0,unresolved=0;
 for(const f of rows){
  const base=scan(f,0),cand=profile.mode===0?base:scan(f,1);
  for(const key of Object.keys(w)){w[key]+=cand.w[key];b[key]+=base.w[key];}
  mismatch+=+!safeSame(base.results,cand.results);selectionMismatch+=+!safeSame(base.selected,cand.selected);
  for(let i=0;i<base.results.length;i++){falsePass+=+(!base.results[i]&&!!cand.results[i]);falseReject+=+(!!base.results[i]&&!cand.results[i]);}
  if(cand.selected)exists++;else unresolved++;
 }
 const referenceWork=b.weightedRows+b.clipVertices+b.cornerChecks+b.projectionChecks;
 const candidateWork=w.weightedRows+w.clipVertices+w.cornerChecks+w.projectionChecks+w.faceChecks;
 return {ok:!mismatch&&!selectionMismatch&&!falsePass&&!falseReject&&!w.guardErrors&&!b.guardErrors&&referenceWork>0,loss:referenceWork?candidateWork/referenceWork:1,views:rows.length,exists,unresolved,mismatch,selectionMismatch,falsePass,falseReject,referenceWork,candidateWork,...w};
}
module.exports={scan,make,evaluate,geometry,impossible,normalInputs,verifyWitness};
