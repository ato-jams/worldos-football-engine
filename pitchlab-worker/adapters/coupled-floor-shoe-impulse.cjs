'use strict';
// Artificial planar two-contact rigid impact. Finite-mass translating shoe,
// spinning sphere, stationary level floor; no pose/force-duration/human claim.
const EPS=1e-8, finite=x=>typeof x==='number'&&Number.isFinite(x), dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),
 norm=a=>Math.hypot(...a),sub=(a,b)=>a.map((x,i)=>x-b[i]),near=(a,b,t=EPS)=>finite(a)&&finite(b)&&Math.abs(a-b)<=t*Math.max(1,Math.abs(a),Math.abs(b)),
 nearv=(a,b,t=EPS)=>Array.isArray(a)&&a.length===b.length&&a.every((x,i)=>near(x,b[i],t)),
 vec=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(x=>finite(x)&&Math.abs(x)<1000);
const unique=(v,a)=>!a.some(x=>nearv(x.j,v.j,1e-9)&&nearv(x.post,v.post,1e-9));
const nFor=f=>[Math.cos(f.angle),Math.sin(f.angle)];
function scope(f){
 return Boolean(f&&f.floorAtContact===true&&f.shoeAtContact===true&&f.onlyTwoContacts===true&&f.fixedStationaryFloor===true&&
   f.translationalShoeOnly===true&&[f.m,f.M,f.R,f.I,f.e,f.muS,f.muG,f.angle].every(finite)&&
   f.m>=.1&&f.m<=2&&f.M>=.2&&f.M<=20&&f.R>=.03&&f.R<=.3&&f.I>=.15*f.m*f.R*f.R&&f.I<=.75*f.m*f.R*f.R&&
   f.e>=0&&f.e<=.8&&f.muS>=0&&f.muS<=1&&f.muG>=0&&f.muG<=1&&
   Math.abs(Math.sin(f.angle))<=.75&&Math.abs(Math.cos(f.angle))>=.65&&vec(f.pre,5)&&Math.abs(f.pre[1])<=1e-11&&
   (f.pre[0]-f.pre[3])*Math.cos(f.angle)+(f.pre[1]-f.pre[4])*Math.sin(f.angle)<-1e-4);
}
function matrix(f){
 const [x,z]=nFor(f),t=[-z,x],C=[[x,z,0,-x,-z],[t[0],t[1],-f.R,-t[0],-t[1]],[0,1,0,0,0],[1,0,f.R,0,0]];
 const inv=[1/f.m,1/f.m,1/f.I,1/f.M,1/f.M];
 return {C,inv,u:C.map(c=>dot(c,f.pre)),W:C.map(c=>C.map(d=>dot(c,d.map((v,i)=>v*inv[i]))))};
}
// Direct pivoted solve of the four physical unknowns. Distinct independent
// oracle below eliminates normal variables before solving scalar tangential pairs.
function linear(A,b){
 const a=A.map((r,i)=>[...r,b[i]]),N=b.length;
 for(let k=0;k<N;k++){
  let j=k;for(let i=k+1;i<N;i++)if(Math.abs(a[i][k])>Math.abs(a[j][k]))j=i;
  if(Math.abs(a[j][k])<1e-12)return null;[a[j],a[k]]=[a[k],a[j]];
  const h=a[k][k];for(let i=k;i<=N;i++)a[k][i]/=h;
  for(let j=0;j<N;j++)if(j!==k){const m=a[j][k];for(let i=k;i<=N;i++)a[j][i]-=m*a[k][i];}
 }
 return a.map(r=>r[N]);
}
function realize(f,j){
 const {C,inv}=matrix(f);
 return {j,post:f.pre.map((v,k)=>v+inv[k]*C.reduce((s,c,i)=>s+c[k]*j[i],0))};
}
// Independent physical closure in coordinates; no dependence on solver branch.
function guard(f,p){
 if(!scope(f)||!p||!vec(p.j,4)||!vec(p.post,5)||(p.pre!==undefined&&!vec(p.pre,5)))return {ok:false,reason:'scope/format'};
 const [N,T,G,H]=p.j,[vx,vz,w,ux,uz]=p.pre??f.pre,[a,b,c,d,e]=p.post,[nx,nz]=nFor(f),tx=-nz,tz=nx;
 if(p.pre&&!nearv(p.pre,f.pre,1e-12))return {ok:false,reason:'pre'};
 const jx=N*nx+T*tx,jz=N*nz+T*tz,un=(vx-ux)*nx+(vz-uz)*nz,ut=(vx-ux)*tx+(vz-uz)*tz-f.R*w;
 const sn=(a-d)*nx+(b-e)*nz,st=(a-d)*tx+(b-e)*tz-f.R*c,gt=a+f.R*c;
 const ball=norm([f.m*(a-vx)-jx-H,f.m*(b-vz)-jz-G]),shoe=norm([f.M*(d-ux)+jx,f.M*(e-uz)+jz]);
 const angular=Math.abs(f.I*(c-w)-f.R*(-T+H)),momentum=norm([f.m*(a-vx)+f.M*(d-ux)-H,f.m*(b-vz)+f.M*(e-uz)-G]);
 const lens=(s,j,lim)=>Math.abs(j)<=lim+EPS&&(Math.abs(s)<=EPS||Math.abs(j+Math.sign(s)*lim)<=EPS);
 const closure=Math.max(ball,shoe,angular,momentum),normal=Math.max(Math.abs(sn+f.e*un),Math.max(0,-b),Math.abs(G*b));
 if(N<=0||G<0||normal>EPS||closure>EPS||!lens(st,T,f.muS*N)||!lens(gt,H,f.muG*G))return {ok:false,reason:'normal/friction/closure'};
 const K=([x,z,w,u,v])=>.5*(f.m*(x*x+z*z)+f.I*w*w+f.M*(u*u+v*v));
 const change=K(p.post)-K(f.pre),work=.5*(N*(un+sn)+T*(ut+st)+G*(vz+b)+H*(vx+f.R*w+gt)),workErr=Math.abs(change-work);
 if(change>EPS||workErr>EPS)return {ok:false,reason:'energy/work'};
 return {ok:true,ball,shoe,angular,momentum,normal,workErr,energyGain:Math.max(0,change),floorImpulse:G,floorTangent:Math.abs(H)};
}
function enumerate(f,mode=1){
 if(!scope(f))return {solutions:[],branches:0};
 const q=mode===0?{...f,muG:0}:f,{u,W}=matrix(q),solutions=[];let branches=0;
 const unit=k=>Array.from({length:4},(_,i)=>i===k?1:0),tan=(k,n,mu,s)=>s===0?W[k]:unit(k).map((x,i)=>x+(i===n?s*mu:0));
 for(const active of [false,true])for(const s of [-1,0,1])for(const g of active?[-1,0,1]:[0]){
  branches++;
  const A=[W[0],tan(1,0,q.muS,s),active?W[2]:unit(2),active?tan(3,2,q.muG,g):unit(3)],
   b=[-(1+q.e)*u[0],s===0?-u[1]:0,active?-u[2]:0,active&&g===0?-u[3]:0],j=linear(A,b);
  if(!j)continue;
  // Canonicalize roundoff-sized negative zero normal; no velocity clamp.
  if(Math.abs(j[2])<1e-12)j[2]=0;
  const p=realize(q,j);if(guard(q,p).ok&&unique(p,solutions))solutions.push(p);
 }
 return {solutions,branches};
}
// Independent closed elimination: express normal impulses as affine
// functions of two tangents, substitute separate friction modes into 2x2;
// construct post by explicit Newton/Euler balances. No matrix()/linear()/realize().
function oracle(f){
 if(!scope(f))return {solutions:[],branches:0};
 const [nx,nz]=nFor(f),tx=-nz,tz=nx,[vx,vz,w,ux,uz]=f.pre,m=f.m,M=f.M,R=f.R,I=f.I,
 A=1/m+1/M,B=1/m,d=R*R/I,P=nz/m,Q=nx/m,L=tz/m,V=tx/m-d,
 u=(vx-ux)*nx+(vz-uz)*nz,t=(vx-ux)*tx+(vz-uz)*tz-R*w,g=vx+R*w,k=-(1+f.e)*u;
 let branches=0;const solutions=[];
 for(const active of [false,true]){
  // N=(k-Q*H-P*G)/A; G=0 (open) or - (P*N+L*T)/B.
  const den=active?A-P*P/B:A;
  const N=[k/den,active?P*L/(B*den):0,-Q/den],
   G=active?[-P*N[0]/B,-(P*N[1]+L)/B,-P*N[2]/B]:[0,0,0];
  const st=[t+L*G[0],A+d+L*G[1],V+L*G[2]],
   gt=[g+Q*N[0],V+Q*N[1],B+d+Q*N[2]];
  for(const s of [-1,0,1])for(const h of active?[-1,0,1]:[0]){
   branches++;
   const a=s===0?st:[s*f.muS*N[0],1+s*f.muS*N[1],s*f.muS*N[2]],
    b=!active?[0,0,1]:h===0?gt:[h*f.muG*G[0],h*f.muG*G[1],1+h*f.muG*G[2]],
    D=a[1]*b[2]-a[2]*b[1];
   if(Math.abs(D)<1e-12)continue;
   const T=(-a[0]*b[2]+a[2]*b[0])/D,H=(-a[1]*b[0]+a[0]*b[1])/D,
    nn=N[0]+N[1]*T+N[2]*H;let gg=G[0]+G[1]*T+G[2]*H;if(Math.abs(gg)<1e-12)gg=0;
   const j=[nn,T,gg,H],jx=nx*nn+tx*T,jz=nz*nn+tz*T,
    p={j,post:[vx+(jx+H)/m,vz+(jz+gg)/m,w+R*(-T+H)/I,ux-jx/M,uz-jz/M]};
   if(guard(f,p).ok&&unique(p,solutions))solutions.push(p);
  }
 }
 return {solutions,branches};
}
function propose(f,mode=1){
 const x=enumerate(f,mode);return {proposal:x.solutions.length===1?x.solutions[0]:null,branches:x.branches,distinct:x.solutions.length};
}
function admission(f,p,o=oracle(f)){
 const g=guard(f,p);if(!g.ok)return g;
 if(o.solutions.length!==1||!nearv(p.j,o.solutions[0].j)||!nearv(p.post,o.solutions[0].post))return {ok:false,reason:'unique independent reference'};
 return g;
}
function rng(seed){return()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296}}
function fixtures(spec){
 const r=rng(spec.seed),out=[];
 for(let j=0;j<spec.count;j++){
  const f={m:.23+.6*r(),M:.5+6*r(),R:.07+.09*r(),e:.05+.45*r(),muS:.03+.8*r(),muG:.02+.83*r(),angle:(spec.family===1?.72:.42)*(2*r()-1)+(j%2?Math.PI:0),floorAtContact:true,shoeAtContact:true,onlyTwoContacts:true,fixedStationaryFloor:true,translationalShoeOnly:true};
  f.I=f.m*f.R*f.R*(.3+.22*r());const [nx,nz]=nFor(f),tx=-nz,tz=nx,vx=3*(r()-.5),spin=20*(r()-.5),closing=.2+3*r(),slip=5*(r()-.5);
  f.pre=[vx,0,spin,vx+closing*nx-slip*tx,closing*nz-slip*tz];
  if(j%17===16)f.floorAtContact=false;else if(j%19===18)f.onlyTwoContacts=false;else if(j%23===22)f.pre[1]=-.3;
  else if(j%29===28){f.pre[3]=vx-nx;f.pre[4]=-nz;}
  else if(j%31===30)f.fixedStationaryFloor=false;
  if(j%11===0)f.muG=0;if(j%13===0)f.muS=0;
  out.push(f);
 }
 return out;
}
function evaluate(profile,spec){
 let opportunities=0,unknown=0,unsupported=0,ambiguous=0,noGuardedReference=0,withheld=0,accepted=0,invalidAdmitted=0,oracleFailures=0,branches=0,oracleBranches=0,cardinalityMismatch=0,activeFloor=0,tangentFloor=0,stickFloor=0;
 const max={ball:0,shoe:0,angular:0,momentum:0,normal:0,workErr:0,energyGain:0,floorImpulse:0,floorTangent:0,refImpulse:0,refPost:0};
 for(const f of fixtures(spec)){
  const o=oracle(f),p=propose(f,profile.mode),a=admission(f,p.proposal,o);oracleBranches+=o.branches;branches+=p.branches;if(profile.mode===1&&p.distinct!==o.solutions.length)cardinalityMismatch++;
  if(o.solutions.length!==1){unknown++;if(!scope(f))unsupported++;else if(o.solutions.length>1)ambiguous++;else noGuardedReference++;if(a.ok)invalidAdmitted++;continue}
  opportunities++;if(!a.ok){withheld++;if(profile.mode===1)oracleFailures++;continue}
  accepted++;if(a.floorImpulse>EPS)activeFloor++;if(a.floorTangent>EPS)tangentFloor++;
  if(a.floorImpulse>EPS&&Math.abs(p.proposal.post[0]+f.R*p.proposal.post[2])<=EPS)stickFloor++;
  for(const k of Object.keys(a))if(k in max)max[k]=Math.max(max[k],a[k]);
  max.refImpulse=Math.max(max.refImpulse,norm(sub(p.proposal.j,o.solutions[0].j)));max.refPost=Math.max(max.refPost,norm(sub(p.proposal.post,o.solutions[0].post)));
 }
 return {ok:!invalidAdmitted&&!oracleFailures&&!cardinalityMismatch,loss:opportunities?withheld/opportunities:0,opportunities,unknown,unsupported,ambiguous,noGuardedReference,withheld,accepted,invalidAdmitted,oracleFailures,branches,oracleBranches,cardinalityMismatch,activeFloor,tangentFloor,stickFloor,...max};
}
module.exports={scope,matrix,guard,enumerate,oracle,propose,admission,fixtures,evaluate};
