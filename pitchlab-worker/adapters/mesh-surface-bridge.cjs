'use strict';
// Public synthetic, closed top-graph mesh to same-centre box bridge.
// Boundary-distance and solid-overlap contracts are deliberately separate.
const P=require('./polynomial-pose-sweep.cjs'),G=require('./swept-path-geometry.cjs');
const {dot,sub,add,mul,norm,cross}=G;
const EPS=1e-9, WIDE=1e-8, MAXN=64;
const finite=(x,l=-5,h=5)=>Number.isFinite(x)&&x>=l&&x<=h;
const vec=(x,l=-5,h=5)=>Array.isArray(x)&&x.length===3&&x.every(v=>finite(v,l,h));
function fanFaces(n){
 const faces=[];
 for(let i=0;i<n;i++){let j=(i+1)%n;faces.push([i,j,n+i],[n+i,j,n+j]);}
 for(let i=1;i<n-1;i++)faces.push([0,i,i+1],[n,n+i,n+i+1]);
 return faces;
}
const key=f=>f.slice().sort((a,b)=>a-b).join(',');
const orient=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
function bounds(v){
 return {lo:[0,1,2].map(i=>Math.min(...v.map(p=>p[i]))),hi:[0,1,2].map(i=>Math.max(...v.map(p=>p[i])))};
}
function validate(m){
 if(!m||!Array.isArray(m.bottom)||!Array.isArray(m.top)||!Array.isArray(m.faces))return null;
 const n=m.bottom.length;if(n<3||n>MAXN||m.top.length!==n||!m.bottom.every(x=>vec(x))||!m.top.every(x=>vec(x)))return null;
 const b=m.bottom,t=m.top,z=b[0][2];
 // Corresponding local footprint columns and flat bottom, exact topology
 // identity (face orientation does not affect unsigned distances).
 for(let i=0;i<n;i++)if(b[i][2]!==z||t[i][0]!==b[i][0]||t[i][1]!==b[i][1]||t[i][2]-z<=8*WIDE)return null;
 const expected=fanFaces(n);
 if(m.faces.length!==expected.length||!m.faces.every(f=>Array.isArray(f)&&f.length===3&&f.every(x=>Number.isInteger(x)&&x>=0&&x<2*n)&&new Set(f).size===3))return null;
 const keys=new Set(m.faces.map(key));if(keys.size!==expected.length||expected.some(f=>!keys.has(key(f))))return null;
 // A strict supporting half-plane for every edge against every non-edge
 // vertex, not merely local turning angle. Excludes self intersections,
 // nonconvexity, collinear/near-degenerate geometry, incomplete graph fan.
 const s=Math.sign(orient(b[0],b[1],b[2]));if(!s)return null;
 for(let i=0;i<n;i++){
  const j=(i+1)%n;
  for(let k=0;k<n;k++)if(k!==i&&k!==j&&s*orient(b[i],b[j],b[k])<=WIDE)return null;
 }
 const vertices=[...b,...t],all=bounds(vertices);
 const center=[b.reduce((x,v)=>x+v[0],0)/n,b.reduce((x,v)=>x+v[1],0)/n,(z+Math.min(...t.map(v=>v[2])))/2];
 const h=[(all.hi[0]-all.lo[0])/2,(all.hi[1]-all.lo[1])/2,center[2]-z-WIDE];
 let scale=1;
 for(let i=0;i<n;i++){
  const j=(i+1)%n,a=b[i],c=b[j],dx=c[0]-a[0],dy=c[1]-a[1];
  // Worst corner of the centred rectangle against an edge.
  scale=Math.min(scale,(s*orient(a,c,center)-WIDE*(1+Math.hypot(dx,dy)))/(Math.abs(dy)*h[0]+Math.abs(dx)*h[1]));
 }
 const inner=[scale*h[0],scale*h[1],h[2]];
 const outer=center.map((c,i)=>Math.max(c-all.lo[i],all.hi[i]-c)+WIDE);
 if(inner.some(v=>v<=WIDE||!Number.isFinite(v))||outer.some(v=>!Number.isFinite(v)))return null;
 const triangles=m.faces.map((f,i)=>{const v=f.map(k=>vertices[k]);return {i,v,...bounds(v)};});
 return {n,b,t,s,z,vertices,triangles,piece:{offset:center,outer,inner}};
}
const sq=a=>dot(a,a);
function triDistance2(p,v){
 // Independent mathematical distance: orthogonal projection if inside
 // a triangle; otherwise minimum of three clamped edge distances.
 const [a,b,c]=v,e=sub(b,a),f=sub(c,a),r=sub(p,a);
 const ee=dot(e,e),ff=dot(f,f),ef=dot(e,f),er=dot(e,r),fr=dot(f,r),den=ee*ff-ef*ef;
 const u=(er*ff-fr*ef)/den,w=(fr*ee-er*ef)/den;
 if(u>=0&&w>=0&&u+w<=1)return sq(sub(r,add(mul(e,u),mul(f,w))));
 let best=Infinity;
 for(const [x,y] of [[a,b],[b,c],[c,a]]){const d=sub(y,x),r=sub(p,x),t=Math.max(0,Math.min(1,dot(r,d)/sq(d)));best=Math.min(best,sq(sub(r,mul(d,t))));}
 return best;
}
function work(){return {triangleTests:0,boxTests:0,nodeVisits:0,solidTests:0,samples:0,buildNodes:0};}
function box2(p,a,w){w.boxTests++;return p.reduce((s,v,i)=>s+Math.max(0,a.lo[i]-v,v-a.hi[i])**2,0);}
function build(ts,leaf,w){
 w.buildNodes++;
 const bb={lo:[0,1,2].map(i=>Math.min(...ts.map(t=>t.lo[i]))),hi:[0,1,2].map(i=>Math.max(...ts.map(t=>t.hi[i])))};
 if(ts.length<=leaf)return {...bb,ts};
 const spans=bb.hi.map((v,i)=>v-bb.lo[i]),ax=spans.indexOf(Math.max(...spans));
 const ss=ts.slice().sort((a,b)=>(a.lo[ax]+a.hi[ax])-(b.lo[ax]+b.hi[ax])||a.i-b.i),mid=ss.length>>1;
 return {...bb,L:build(ss.slice(0,mid),leaf,w),R:build(ss.slice(mid),leaf,w)};
}
function solidInside(mesh,p,w){
 w.solidTests++;
 if(p[2]<mesh.z)return false;
 const {b,t,s,n}=mesh;
 // Exact fan-height computation, separate from boundary distance. At a
 // shared edge both roof interpolation values agree mathematically.
 for(let i=1;i<n-1;i++){
  const a=b[0],q=b[i],r=b[i+1],D=orient(a,q,r);
  const u=orient(a,p,r)/D,v=orient(a,q,p)/D;
  if(u>=0&&v>=0&&u+v<=1){return p[2]<=(1-u-v)*t[0][2]+u*t[i][2]+v*t[i+1][2];}
 }
 return false;
}
function nearest(mesh,p,solid,mode,w,tree){
 if(solid&&solidInside(mesh,p,w))return {d2:0,index:-1};
 let best=Infinity,index=-1;
 const consider=t=>{w.triangleTests++;const d=triDistance2(p,t.v);if(d<best||d===best&&(index<0||t.i<index)){best=d;index=t.i;}};
 // Conservative slack only permits extra exact work. Equality is not pruned.
 const skip=(lb)=>lb>best+EPS*(1+Math.abs(best));
 if(mode===0)for(const t of mesh.triangles)consider(t);
 else if(mode===1)for(const t of mesh.triangles){if(!skip(box2(p,t,w)))consider(t);}
 else{
  const visit=(node,lb)=>{w.nodeVisits++;if(skip(lb))return;if(node.ts){for(const t of node.ts)if(!skip(box2(p,t,w)))consider(t);return;}
   const l=box2(p,node.L,w),r=box2(p,node.R,w);
   if(l<=r){visit(node.L,l);visit(node.R,r);}else{visit(node.R,r);visit(node.L,l);}
  };
  visit(tree,box2(p,tree,w));
 }
 return {d2:best,index};
}
function validPose(p){return Array.isArray(p)&&p.length===5&&p.every(x=>finite(x,-20,20))&&Math.abs(p[4])<=Math.PI/2;}
function rigidFrame(p,pivots){
 const axes=P.pieceAxes(p[3],p[4]),k=pivots[p[4]>=0?0:1],offset=[k,0,0];
 // Rz(yaw) pivot + Rz(yaw)Ry(-pitch)(-pivot), exactly the
 // independently defined centre transform for the local origin.
 const origin=add(add(p.slice(0,3),[k*Math.cos(p[3]),k*Math.sin(p[3]),0]),G.apply(axes,mul(offset,-1)));
 return {origin,axes};
}
function localPoint(p,pivots,ball){
 const f=rigidFrame(p,pivots),r=sub(ball,f.origin);return f.axes.map(a=>dot(r,a));
}
function sweep(mesh,f,mode,w,tree){
 if(!f||!validPose(f.a)||!validPose(f.b)||!vec(f.ballA,-20,20)||!vec(f.ballB,-20,20)||!finite(f.radius,.0001,2)||!finite(f.margin,0,.3)||!['surface','solid'].includes(f.contract)||!['free','plant'].includes(f.pivotMode)||f.pivotMode!==f.endPivotMode||!Array.isArray(f.pivots)||f.pivots.length!==2||!f.pivots.every(x=>finite(x,-1,1))||!Number.isInteger(f.depth)||f.depth<0||f.depth>12)return {kind:'unknown',reason:'premise',witness:null,gap:null};
 const pivots=f.pivotMode==='free'?[0,0]:f.pivots;
 // For any vertex, radius from pitch pivot and yaw bound including pivot
 // offset; convex norms extend to all faces/interior. At pitch zero both
 // planted-pivot branches agree. The free/plant pivot rule cannot switch.
 let rp=0,ry=0;for(const x of mesh.vertices)for(const k of pivots){const r=norm(sub(x,[k,0,0]));rp=Math.max(rp,r);ry=Math.max(ry,r+Math.abs(k));}
 const rel=norm(sub(sub(f.ballB,f.b.slice(0,3)),sub(f.ballA,f.a.slice(0,3))));
 const L=rel+ry*Math.abs(f.b[3]-f.a[3])+rp*Math.abs(f.b[4]-f.a[4]);
 function sample(u){w.samples++;const p=G.lerp(f.a,f.b,u),ball=G.lerp(f.ballA,f.ballB,u);return Math.sqrt(nearest(mesh,localPoint(p,pivots,ball),f.contract==='solid',mode,w,tree).d2)-f.radius;}
 function cert(lo,hi,k,a,b){
  const span=L*(hi-lo);
  if(a!=null&&b!=null&&(a+b-span)/2-EPS>f.margin)return {kind:'clear',reason:'bound',witness:null,gap:null};
  const u=(lo+hi)/2,g=sample(u);
  if(g-span/2-EPS>f.margin)return {kind:'clear',reason:'bound',witness:null,gap:null};
  if(g<f.margin-EPS)return {kind:'reject',reason:'sample',witness:u,gap:g};
  if(k===0||L===0)return {kind:'unknown',reason:'depth',witness:null,gap:null};
  if(a==null){a=sample(lo);b=sample(hi);}
  if((a+b-span)/2-EPS>f.margin)return {kind:'clear',reason:'bound',witness:null,gap:null};
  const left=cert(lo,u,k-1,a,g);if(left.kind==='reject')return left;
  const right=cert(u,hi,k-1,g,b);if(right.kind==='reject')return right;
  return left.kind==='unknown'||right.kind==='unknown'?{kind:'unknown',reason:'depth',witness:null,gap:null}:{kind:'clear',reason:'bound',witness:null,gap:null};
 }
 return cert(0,1,f.depth,null,null);
}
// Bridge to the existing polynomial envelope. Only a known fixed pivot
// rule and validated actual closed mesh give the shape premise. If caller
// asks for boundary separation, only a clear of the solid can be used;
// solid overlap is NOT a surface collision witness.
function asPolynomialFoot(mesh,p,pivots,mode,endMode){
 if(!mesh||!['free','plant'].includes(mode)||mode!==endMode||!Array.isArray(pivots)||pivots.length!==2||!pivots.every(x=>finite(x,-1,1)))return null;
 return {p,pivots:mode==='free'?[0,0]:pivots,pieces:[mesh.piece]};
}
function admitPolynomial(r,contract){
 if(contract==='solid')return r;
 if(contract==='surface')return r.kind==='reject'&&r.reason==='ball'?{kind:'unknown',reason:'solid-only-witness'}:r;
 return {kind:'unknown',reason:'unknown-contract'};
}
const rng=seed=>()=>((seed=(Math.imul(1664525,seed)+1013904223)>>>0)/2**32);
function syntheticMesh(rec){
 const r=rng(rec.seed),n=rec.family?9+2*(rec.index%4):6+2*(rec.index%3),hx=.09+.14*r(),hy=.055+.085*r(),z=.005*(r()-.5),phase=(r()-.5)*.7;
 const b=Array.from({length:n},(_,i)=>[hx*Math.cos(phase+2*Math.PI*i/n),hy*Math.sin(phase+2*Math.PI*i/n),z]);
 if(rec.index%2)b.reverse();const top=b.map(v=>[v[0],v[1],z+.055+.070*r()]);
 const faces=fanFaces(n);if(rec.family)faces.reverse();return {bottom:b,top,faces};
}
function syntheticQuery(rec,view,mesh){
 const r=rng((rec.seed+Math.imul(view+1,91883))>>>0),p=mesh.piece,h=p.outer,k=p.offset;
 const yaw=(r()-.5)*4,pitch=(r()-.5)*.5,pos=[r()-.5,r()-.5,.2+.24*r()],step=[.30*(r()-.5),.3*(r()-.5),.13*(r()-.5)];
 let a=[...pos,yaw,pitch],b=[...add(pos,step),yaw+(r()-.5)*.9,-pitch],pivots=[-.045-.08*r(),.06+.09*r()],pivotMode=view%3===0?'free':'plant';
 const pv=pivotMode==='free'?[0,0]:pivots,world=(pose,x)=>P.center(pose,{offset:x},pv);
 let localA=[k[0]+h[0]*1.8,k[1],k[2]+h[2]*.5],localB=[k[0]+h[0]*1.8,k[1]+h[1]*.4,k[2]],radius=.008+.022*r(),contract=view%2?'solid':'surface',margin=.001;
 if(view===1||view===2){localA=[k[0]+h[0]*1.7,k[1],k[2]];localB=[k[0]-h[0]*1.7,k[1],k[2]];} // passes through
 if(view===3||view===4){localA=k.slice();localB=k.slice();a=b.slice();radius=Math.min(...p.inner)*.25;contract=view===3?'solid':'surface';} // enclosed ball
 if(view===5||view===6){const v=mesh.vertices[(rec.index+view)%mesh.vertices.length];localA=add(v,[0,0,.012]);localB=add(v,[0,0,.02]);radius=.017;} // near vertex
 if(view===7){localA=[k[0],k[1]+h[1],k[2]];localB=localA.slice();radius=.01;}
 if(view===8){localA=[k[0]-h[0]*2,k[1]-h[1]*2,k[2]-h[2]*2];localB=[k[0]+h[0]*2,k[1]+h[1]*2,k[2]+h[2]*2];radius=.013;}
 if(view===9){a=b.slice();localA=add(mesh.b[0],[0,0,-.02]);localB=localA.slice();radius=.020; margin=0;} // exact tangent, unknown possible
 if(view===10){localA=add(k,[0,0,h[2]*3]);localB=add(localA,[h[0],0,0]);}
 if(view===11){localA=k;localB=k;}
 return {a,b,ballA:world(a,localA),ballB:world(b,localB),pivots,pivotMode,endPivotMode:view===11?(pivotMode==='free'?'plant':'free'):pivotMode,radius,margin,contract,depth:8};
}
function evaluate({mode},rec){
 if(![0,1,2,3].includes(mode)||!Number.isSafeInteger(rec.seed)||!Number.isInteger(rec.index)||![0,1].includes(rec.family))return {ok:false,loss:1e9};
 const mesh=validate(syntheticMesh(rec));if(!mesh)return {ok:false,loss:1e9};
 const refW=work(),trialW=work(),tree=mode>=2?build(mesh.triangles,mode===2?2:4,trialW):null,rows=[];
 for(let view=0;view<12;view++){
  const f=syntheticQuery(rec,view,mesh),a=sweep(mesh,f,0,refW),b=mode?sweep(mesh,f,mode,trialW,tree):a;
  rows.push({view,contract:f.contract,reference:a.kind,result:b.kind,referenceReason:a.reason,reason:b.reason,referenceWitness:a.witness,witness:b.witness,gap:b.gap,mismatch:Number(JSON.stringify(a)!==JSON.stringify(b)),falseClear:Number(b.kind==='clear'&&a.kind!=='clear'),falseReject:Number(b.kind==='reject'&&a.kind!=='reject')});
 }
 if(!mode)Object.assign(trialW,refW);
 const count=k=>rows.reduce((s,v)=>s+v[k],0);
 // Loss is count of exact triangle-distance primitive evaluations (not
 // elapsed-time or CPU estimates). Report extra box work/build separately.
 return {ok:count('mismatch')===0,loss:trialW.triangleTests/Math.max(1,refW.triangleTests),views:rows.length,rows,
  mismatches:count('mismatch'),falseClear:count('falseClear'),falseReject:count('falseReject'),referenceWork:refW,trialWork:trialW};
}
module.exports={validate,fanFaces,triDistance2,work,box2,build,solidInside,nearest,rigidFrame,localPoint,sweep,asPolynomialFoot,admitPolynomial,syntheticMesh,syntheticQuery,evaluate};
