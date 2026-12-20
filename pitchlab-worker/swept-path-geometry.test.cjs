'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),g=require('./adapters/swept-path-geometry.cjs');
const rng=seed=>()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};
const {piece,rotation,apply,add,sub,mul,dot,norm,lerp,cross}=g;
const box=(a,b=[.12,.05,.04],axes=rotation())=>piece(a,a,b,axes);
const form=(A,B,ball={p0:[0,5,1],p1:[0,5,1],radius:.08,error:0})=>({knownSimultaneousCoverage:true,certifiedShapeBounds:true,certifiedMotionBounds:true,noNewBallContact:true,groundNormal:[0,0,1],groundPoint:[0,0,0],floorBand:.002,segments:[{dt:1.2,feet:[[A],[B]],ball}]});
const verdict=(f,kind,reason)=>{for(let mode=0;mode<5;mode++){const q=g.check(f,mode);assert.equal(q.kind,kind);if(reason!==undefined)assert.equal(q.reason,reason);}};
test('sphere passes through box although both endpoints are clear',()=>{
 const f=form(box([0,0,1]),box([0,2,1]),{p0:[-1,0,1],p1:[1,0,1],radius:.08,error:0});
 assert(norm(sub(f.segments[0].ball.p0,f.segments[0].feet[0][0].p0))>.5);
 assert(norm(sub(f.segments[0].ball.p1,f.segments[0].feet[0][0].p1))>.5);
 verdict(f,'reject','ball');
});
test('crossing feet between clear endpoints',()=>verdict(form(piece([-1,0,1],[1,0,1],[.12,.05,.04]),piece([1,0,1],[-1,0,1],[.12,.05,.04])),'reject','inter-foot'));
test('overlapping swept world regions at different times are not a simultaneous overlap',()=>verdict(form(piece([-1,0,1],[0,0,1],[.12,.05,.04]),piece([0,0,1],[1,0,1],[.12,.05,.04])),'clear'));
test('sphere grazes exactly once stays unknown',()=>verdict(form(box([0,0,1]),box([0,2,1]),{p0:[-1,.13,1],p1:[1,.13,1],radius:.08,error:0}),'unknown','ball'));
test('sphere strict small inside/outside are distinct',()=>{
 for(const delta of [-1e-5,1e-5])verdict(form(box([0,0,1]),box([0,2,1]),{p0:[-1,.13+delta,1],p1:[1,.13+delta,1],radius:.08,error:0}),delta<0?'reject':'clear');
});
test('identical feet crossing time constraints include both endpoints',()=>{
 const A=box([0,0,1]), B=piece([1,0,1],[.12+.12-.0001,0,1],[.12,.05,.04]);
 verdict(form(A,B),'reject','inter-foot');
 B.p1[0]=.24;verdict(form(A,B),'unknown','inter-foot');
 B.p1[0]=.2401;verdict(form(A,B),'clear');
});
test('missing certified path, shape, or no-contact premise declines',()=>{
 for(const key of ['knownSimultaneousCoverage','certifiedShapeBounds','certifiedMotionBounds','noNewBallContact']){
  const f=form(box([0,0,1]),box([1,0,1]));f[key]=false;verdict(f,'unknown','unknown-premise');
 }
});
test('invalid basis, bounds or time decline',()=>{
 for(const kind of [0,1,2,3,4]){
  const f=form(box([0,0,1]),box([1,0,1]));const a=f.segments[0].feet[0][0];
  if(kind===0)a.axes[0]=[1,.2,0];if(kind===1)a.inner[0]=a.outer[0]*2;
  if(kind===2)a.angleError=Infinity;if(kind===3)f.segments[0].dt=0;if(kind===4)a.centerError=-1;
  verdict(f,'unknown','unknown-premise');
 }
});
test('outer-only enclosure cannot prove overlap',()=>{
 const A=box([0,0,1]);A.inner=null;
 verdict(form(A,box([0,2,1]),{p0:[-1,0,1],p1:[1,0,1],radius:.08,error:0}),'unknown','ball');
 verdict(form(A,box([0,.03,1])),'unknown','inter-foot');
});
test('inner and outer geometry are not interchangeable',()=>{
 const A=box([0,0,1]);A.inner=[.08,.02,.03];
 verdict(form(A,box([0,2,1]),{p0:[-1,.12,1],p1:[1,.12,1],radius:.08,error:0}),'unknown','ball');
});
test('strictly robust sphere collision and uncertainty mixed cases',()=>{
 const A=piece([0,0,1],[0,0,1],[.12,.05,.04],rotation(.37,.2),.002,.03);
 verdict(form(A,box([0,2,1]),{p0:[-1,0,1],p1:[1,0,1],radius:.08,error:.004}),'reject','ball');
 verdict(form(A,box([0,2,1]),{p0:[-1,0,1],p1:[1,0,1],radius:.08,error:.2}),'unknown','ball');
});
test('rotation and translation error may prevent clear proof',()=>{
 const A=box([0,0,.07]);A.angleError=.35;
 verdict(form(A,box([0,2,1])),'unknown','floor');
});
test('floor band robust clearance, penetration, unknown',()=>{
 const B=box([0,2,1]);
 verdict(form(piece([0,0,.1],[0,0,.06],[.12,.05,.04]),B),'clear');
 verdict(form(piece([0,0,.1],[0,0,.01],[.12,.05,.04]),B),'reject','floor');
 verdict(form(piece([0,0,.1],[0,0,.041],[.12,.05,.04],rotation(),.005),B),'unknown','floor');
});
test('near parallel nonzero cross axes never manufacture penetration',()=>{
 const A=box([0,0,1]),B=box([.02,0,1],[.12,.05,.04],rotation(1e-11));
 verdict(form(A,B),'unknown','inter-foot');
 B.p0[1]=B.p1[1]=.3;verdict(form(A,B),'clear');
});
test('first strict failed segment canonical; unknown is not an early stop',()=>{
 const f=form(box([0,0,1]),box([0,2,1]),{p0:[-1,.13,1],p1:[1,.13,1],radius:.08,error:0});
 f.segments.push({dt:.7,feet:[[box([0,0,1])],[box([0,2,1])]],ball:{p0:[1,.13,1],p1:[0,0,1],radius:.08,error:0}});
 for(let mode=0;mode<5;mode++){const q=g.check(f,mode);assert.equal(q.kind,'reject');assert.equal(q.segment,1);assert(q.physicalTime>=1.2&&q.physicalTime<=1.9);}
});
// Independent point/triangle distance. The reference obtains point/box
// distance from the twelve boundary triangles, then uses a monotone
// ternary minimization of the convex distance along a line. No active-set
// partition, coordinate clamping, or swept SAT from adapter is reused.
const len2=x=>dot(x,x);
function triangleDistance2(p,a,b,c){
 const ab=sub(b,a),ac=sub(c,a),ap=sub(p,a),d1=dot(ab,ap),d2=dot(ac,ap);
 if(d1<=0&&d2<=0)return len2(ap);
 const bp=sub(p,b),d3=dot(ab,bp),d4=dot(ac,bp);
 if(d3>=0&&d4<=d3)return len2(bp);
 const vc=d1*d4-d3*d2;
 if(vc<=0&&d1>=0&&d3<=0)return len2(sub(p,add(a,mul(ab,d1/(d1-d3)))));
 const cp=sub(p,c),d5=dot(ab,cp),d6=dot(ac,cp);
 if(d6>=0&&d5<=d6)return len2(cp);
 const vb=d5*d2-d1*d6;
 if(vb<=0&&d2>=0&&d6<=0)return len2(sub(p,add(a,mul(ac,d2/(d2-d6)))));
 const va=d3*d6-d5*d4;
 if(va<=0&&d4-d3>=0&&d5-d6>=0){const w=(d4-d3)/(d4-d3+d5-d6);return len2(sub(p,add(b,mul(sub(c,b),w))));}
 const n=cross(ab,ac);return dot(ap,n)**2/len2(n);
}
function triangles(h){
 const out=[];
 for(let k=0;k<3;k++)for(const sign of [-1,1]){
  const u=(k+1)%3,v=(k+2)%3,P=(a,b)=>{const z=[0,0,0];z[k]=sign*h[k];z[u]=a*h[u];z[v]=b*h[v];return z;};
  const A=P(-1,-1),B=P(1,-1),C=P(1,1),D=P(-1,1);out.push([A,B,C],[A,C,D]);
 }return out;
}
function independentPoint(q,h,mesh=triangles(h)){
 // Halfspace inside query only; surface distance from triangle routine.
 if(q.every((x,i)=>Math.abs(x)<=h[i]))return 0;
 return Math.sqrt(Math.min(...mesh.map(t=>triangleDistance2(q,...t))));
}
function independentMin(q,h){
 const mesh=triangles(h),D=t=>independentPoint(lerp(q[0],q[1],t),h,mesh);
 let lo=0,hi=1;for(let i=0;i<100;i++){const a=(lo*2+hi)/3,b=(lo+hi*2)/3;if(D(a)<D(b))hi=b;else lo=a;}
 return Math.min(D(0),D(1),D((lo+hi)/2));
}
test('independent surface-triangle convex minimization agrees on 640 arbitrary swept point paths',()=>{
 const r=rng(283917);
 for(let i=0;i<640;i++){
  const h=[.02+.3*r(),.02+.2*r(),.02+.15*r()],q=Array.from({length:2},()=>Array.from({length:3},()=>1.6*(r()-.5)));
  if(i%7===0)q[1]=q[0].slice();if(i%9===0)q[1][1]=q[0][1];
  const exact=g.segmentBox(q,h,g.work()),reference=independentMin(q,h);
  assert(Math.abs(exact.d-reference)<3e-9,JSON.stringify({q,h,exact,reference}));
  assert(Math.abs(independentPoint(lerp(q[0],q[1],exact.at),h)-reference)<3e-9);
 }
});
// Independent four-dimensional feasibility. A point (x,y,z) and one
// simultaneous time t must satisfy six halfspaces of each moving solid
// plus 0<=t<=1. Enumerate 4-plane intersections in this bounded polytope
// instead of using any separating axis or Minkowski radius.
function solve4(M,C){
 const a=M.map((r,i)=>[...r,C[i]]);
 for(let i=0;i<4;i++){
  let p=i;for(let j=i+1;j<4;j++)if(Math.abs(a[j][i])>Math.abs(a[p][i]))p=j;
  if(Math.abs(a[p][i])<1e-10)return null;
  [a[p],a[i]]=[a[i],a[p]];
  const d=a[i][i];for(let k=i;k<=4;k++)a[i][k]/=d;
  for(let j=0;j<4;j++)if(j!==i){const v=a[j][i];for(let k=i;k<=4;k++)a[j][k]-=v*a[i][k];}
 }
 return a.map(x=>x[4]);
}
function halfspaces(p,h=p.outer){
 const v=sub(p.p1,p.p0),out=[];
 for(let i=0;i<3;i++)for(const s of [-1,1]){
  const a=mul(p.axes[i],s);out.push({n:[...a,-dot(a,v)],c:h[i]+dot(a,p.p0)});
 }return out;
}
function independentSweep(a,b){
 const rows=[...halfspaces(a),...halfspaces(b),{n:[0,0,0,-1],c:0},{n:[0,0,0,1],c:1}],verts=[];
 for(let i=0;i<11;i++)for(let j=i+1;j<12;j++)for(let k=j+1;k<13;k++)for(let l=k+1;l<14;l++){
  const fs=[rows[i],rows[j],rows[k],rows[l]],z=solve4(fs.map(x=>x.n),fs.map(x=>x.c));
  if(z&&rows.every(x=>dot(x.n,z)<=x.c+1e-9))verts.push(z);
 }
 if(!verts.length)return 'clear';
 const center=[0,0,0,0];for(const v of verts)for(let k=0;k<4;k++)center[k]+=v[k]/verts.length;
 if(rows.slice(0,12).every(x=>dot(x.n,center)<x.c-5e-7))return 'reject';
 return 'unknown';
}
test('independent 4D simultaneous halfspace oracle for 220 nondegenerate moving OBB pairs',()=>{
 const r=rng(719983);let clear=0,reject=0,unknown=0;
 for(let i=0;i<220;i++){
  const p=()=>Array.from({length:3},()=>.65*(r()-.5)),h=()=>[.09+.13*r(),.04+.10*r(),.03+.08*r()],R=()=>rotation(4*(r()-.5),2*(r()-.5),2*(r()-.5));
  const A=piece(p(),p(),h(),R()),B=piece(p(),p(),h(),R());
  if(i%3===0){B.p0[1]+=1.2;B.p1[1]+=1.2;}
  const ref=independentSweep(A,B);if(ref==='clear')clear++;else if(ref==='reject')reject++;else unknown++;
  for(const fast of [false,true]){
   const q=g.satSweep(g.preparePiece(A),g.preparePiece(B),g.work(),fast);
   if(ref!=='unknown')assert.equal(q.kind,ref,JSON.stringify({i,ref,q}));
  }
 }
 assert(clear>30&&reject>30,JSON.stringify({clear,reject,unknown}));
});
// Independent perturbation checks: random physical pose within certified
// error, independently measured exact point/solid distance using triangles.
function randomUnit(r){let x;do{x=Array.from({length:3},()=>2*r()-1);}while(norm(x)<.03||norm(x)>1);return mul(x,1/norm(x));}
function Rodrigues(v,n,angle){return add(add(mul(v,Math.cos(angle)),mul(cross(n,v),Math.sin(angle))),mul(n,dot(n,v)*(1-Math.cos(angle))));}
test('certified ball envelopes withstand bounded actual pose/ball perturbations',()=>{
 const r=rng(17229);let clear=0,reject=0,mixed=0,checks=0;
 for(let i=0;i<160;i++){
  const h=[.08+.1*r(),.04+.04*r(),.03+.04*r()],R=rotation(3*r(),.5*r(),.4*r()),p=piece([0,0,.5],[.05,.1,.55],h,R,.002+.018*r(),.025+.3*r(),h.map(x=>x*.8));
  const base=i%3===0?.8:i%3===1?0:h[1]+.04,ball={p0:add(p.p0,apply(R,[-.4,base,0])),p1:add(p.p1,apply(R,[.45,base,0])),radius:.075,error:.02*r()};
  const b=g.ball(g.preparePiece(p),ball,g.work(),true);if(b.kind==='clear')clear++;else if(b.kind==='reject')reject++;else{mixed++;continue;}
  for(let j=0;j<40;j++){
   const t=b.kind==='reject'?b.at:r(),n=randomUnit(r),theta=p.angleError*(2*r()-1),axes=R.map(a=>Rodrigues(a,n,theta));
   const center=add(lerp(p.p0,p.p1,t),mul(randomUnit(r),r()*p.centerError)),s=add(lerp(ball.p0,ball.p1,t),mul(randomUnit(r),r()*ball.error));
   const q=axes.map(a=>dot(sub(s,center),a));
   const d=independentPoint(q,b.kind==='clear'?p.outer:p.inner);
   if(b.kind==='clear')assert(d>ball.radius);else assert(d<ball.radius);checks++;
  }
 }
 assert(clear>20&&reject>20&&mixed>0&&checks>2500,JSON.stringify({clear,reject,mixed,checks}));
});
test('fixed seeds, all profiles and holdout unions match canonical continuous labels but not necessarily witness time',()=>{
 const r=rng(97643);for(let family=0;family<2;family++)for(let i=0;i<8;i++){
  const rec={seed:Math.floor(r()*2**31),index:i,family};
  for(let mode=0;mode<=4;mode++){const a=g.evaluate({mode},rec);assert(a.ok);assert.equal(a.falseClear+a.falseReject+a.mismatches,0);}
 }
});

test('nominal discontinuity or incompatible orientation envelope does not certify a path',()=>{
 const f=form(box([0,0,1]),box([0,2,1]));f.segments.push(structuredClone(f.segments[0]));
 f.segments[1].feet[0][0].p0[0]=.03;verdict(f,'unknown','unknown-premise');
 f.segments[1].feet[0][0].p0[0]=0;f.segments[1].feet[0][0].axes=rotation(.05);verdict(f,'unknown','unknown-premise');
 f.segments[0].feet[0][0].angleError=.05;verdict(f,'clear');
});
test('certified inter-foot envelopes withstand independently checked actual simultaneous poses',()=>{
 const r=rng(319067);let clear=0,reject=0,checks=0;
 for(let i=0;i<84;i++){
  const h=[.09+.05*r(),.04+.03*r(),.035+.02*r()],A=piece([-.35,0,.5],[.35,0,.5],h,rotation(.2+r()*.5,.15,.01),.002,.03,h.map(x=>x*.85));
  const d=i%3===0?.8:i%3===1?0:.12,B=piece([.35,d,.5],[-.35,d,.5],h,rotation(-.2-r()*.5,-.15,.09),.002,.03,h.map(x=>x*.85));
  const q=g.satSweep(g.preparePiece(A),g.preparePiece(B),g.work(),true);if(q.kind==='clear')clear++;else if(q.kind==='reject')reject++;else continue;
  for(let j=0;j<8;j++){
   const t=q.kind==='reject'?q.at:r(),actual=p=>{
    const n=randomUnit(r),theta=p.angleError*(2*r()-1),axes=p.axes.map(a=>Rodrigues(a,n,theta)),c=add(lerp(p.p0,p.p1,t),mul(randomUnit(r),r()*p.centerError));
    return box(c,q.kind==='clear'?p.outer:p.inner,axes);
   };
   const ref=independentSweep(actual(A),actual(B));assert.equal(ref,q.kind,JSON.stringify({i,q,ref}));checks++;
  }
 }
 assert(clear>20&&reject>20&&checks>300,JSON.stringify({clear,reject,checks}));
});
