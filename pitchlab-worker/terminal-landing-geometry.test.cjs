'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),a=require('./adapters/terminal-landing-geometry.cjs');
const {box,rotation,work,dot,cross,add,sub,mul,norm,apply}=a,EPS=2e-8;
const unit=x=>mul(x,1/norm(x)),rand=seed=>()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};
function base(){return {knownTerminalPose:true,knownSimultaneousState:true,knownArrivalRegion:true,fixedPieceGeometry:true,planarFullSoleRequired:true,feet:[[box([0,0,.03],[.12,.04,.03])],[box([.45,0,.03],[.1,.04,.03])]],soleIndex:0,groundNormal:[0,0,1],groundPoint:[0,0,0],angleCos:Math.cos(.06),floorBand:.002,ball:{c:[.8,.5,.2],radius:.08,uncertainty:0}};}
const result=(f,m=0)=>{const q=a.check(f,m);return [q.kind,q.reason];},all=(f,expected)=>{for(let m=0;m<5;m++)assert.deepEqual(result(f,m),expected);};
test('known planar full sole and separated terminal feet/ball clear; not a path proof',()=>all(base(),['clear','terminal-guards-clear']));
test('tilted or high full-contact sole reject; other foot floor penetration reject',()=>{
 let f=base();f.feet[0][0]=box([0,0,.03],[.12,.04,.03],rotation(0,.4));all(f,['reject','floor-pose']);
 f=base();f.feet[0][0].c[2]+=.03;all(f,['reject','floor-pose']);
 f=base();f.feet[1][0].c[2]-=.03;all(f,['reject','floor-pose']);
});
test('sole-band boundary and exact requested normal threshold stay unknown',()=>{
 let f=base();f.feet[0][0].c[2]+=.002;all(f,['unknown','floor-pose']);
 f=base();f.angleCos=1;all(f,['unknown','floor-pose']);
});
test('arrival ball at toe or other-foot center rejects actual finite solid overlap',()=>{
 let f=base();f.ball.c=[.16,0,.03];all(f,['reject','arrival-ball-overlap']);
 f=base();f.ball.c=f.feet[1][0].c;all(f,['reject','arrival-ball-overlap']);
});
test('ball tangency and mixed uncertainty cannot reject; wholly penetrating arrival region can',()=>{
 let f=base();f.ball.c=[.20,0,.03];all(f,['unknown','arrival-ball-overlap']);
 f.ball.c=[.16,0,.03];f.ball.uncertainty=.06;all(f,['unknown','arrival-ball-overlap']);
 f.ball.c=[0,0,.03];f.ball.uncertainty=.02;all(f,['reject','arrival-ball-overlap']);
 f.ball.c=[.30,.30,.03];f.ball.uncertainty=.025;all(f,['clear','terminal-guards-clear']);
});
test('inter-foot touch unknown vs toe penetration reject and small positive gap clear',()=>{
 let f=base();f.feet[1][0].c=[.22,0,.03];all(f,['unknown','inter-foot-overlap']);
 f.feet[1][0].c[0]-=.00001;all(f,['reject','inter-foot-overlap']);
 f.feet[1][0].c[0]+=.00002;all(f,['clear','terminal-guards-clear']);
});
test('convex-piece union checks each cross pair; little toe piece may cause reject',()=>{
 let f=base();f.feet[0].push(box([.34,0,.03],[.04,.02,.025]));all(f,['reject','inter-foot-overlap']);
 f=base();f.feet[0].push(box([.22,0,.03],[.04,.02,.025]));f.ball.c=[.24,0,.06];all(f,['reject','arrival-ball-overlap']);
});
test('unknown model/timing/full sole premise and invalid geometry are not classified as clear/reject',()=>{
 for(const k of ['knownTerminalPose','knownSimultaneousState','knownArrivalRegion','fixedPieceGeometry','planarFullSoleRequired']){const f=base();f[k]=false;all(f,['unknown','unknown-model-premise']);}
 const f=base();f.feet[0][0].axes[1]=[1,0,0];all(f,['unknown','unknown-model-premise']);
});
test('proper priority if floor, ball and foot overlap coexist',()=>{let f=base();f.feet[0][0].c[2]=-.02;f.feet[1][0].c=[0,0,.03];f.ball.c=[0,0,0];all(f,['reject','floor-pose']);});
// Independent oracle for OBB/OBB: enumerate vertices of intersection
// of its 12 halfspaces. Any nonempty bounded intersection has a vertex.
// Strict interior via centroid of all feasible vertices. Deliberate
// near-contact numerical cases are unknown, not forced agreement.
function planeOracle(x,y){
 const origin=x.c,planes=[x,y].flatMap(b=>b.axes.flatMap((n,i)=>[-1,1].map(s=>{const v=mul(n,s);return {n:v,b:dot(v,sub(b.c,origin))+b.h[i]};}))),points=[];
 for(let i=0;i<planes.length;i++)for(let j=i+1;j<planes.length;j++)for(let k=j+1;k<planes.length;k++){
  const p=planes[i],q=planes[j],r=planes[k],d=dot(p.n,cross(q.n,r.n));if(Math.abs(d)<1e-10)continue;
  const v=mul(add(add(mul(cross(q.n,r.n),p.b),mul(cross(r.n,p.n),q.b)),mul(cross(p.n,q.n),r.b)),1/d);
  if(planes.every(h=>dot(h.n,v)<=h.b+1e-9))points.push(v);
 }
 if(!points.length)return 'clear';
 const c=mul(points.reduce(add,[0,0,0]),1/points.length);
 return planes.every(h=>dot(h.n,c)<h.b-1e-7)?'reject':'unknown';
}
test('independent halfspace vertices oracle on 650 rotated full-dimensional pairs',()=>{
 const r=rand(718391);let counts={clear:0,reject:0,unknown:0};
 for(let i=0;i<650;i++){
  const h=()=>[.02+.15*r(),.017+.07*r(),.025+.055*r()],R=()=>rotation((r()-.5)*6,(r()-.5)*2,(r()-.5)*2);
  const x=box([0,0,0],h(),R()),y=box([(r()-.5)*.46,(r()-.5)*.3,(r()-.5)*.23],h(),R()),oracle=planeOracle(x,y);counts[oracle]++;
  for(const analytic of [false,true])for(const early of [false,true])for(const shortcut of [false,true]){
   const q=a.sat(x,y,work(),{analytic,early,shortcut});if(oracle!=='unknown')assert.equal(q,oracle,`${i} ${analytic} ${early} ${shortcut}`);
   if(oracle==='unknown')assert.notEqual(q,'reject');
  }
 }
 assert.ok(counts.clear>=150&&counts.reject>=150);
});
// Face/edge closest-point oracle: nearest point on triangle based on
// projection to its plane, then clamped edges. Does not use the adapter's
// local OBB clamping distance. For an inside point distance to solid is 0.
function triangleDist(p,x,y,z){
 const u=sub(y,x),v=sub(z,x),n=unit(cross(u,v)),q=sub(p,mul(n,dot(sub(p,x),n))),w=sub(q,x),uu=dot(u,u),uv=dot(u,v),vv=dot(v,v),wu=dot(w,u),wv=dot(w,v),d=uu*vv-uv*uv,r=(wu*vv-wv*uv)/d,s=(wv*uu-wu*uv)/d;
 if(r>=0&&s>=0&&r+s<=1)return norm(sub(p,q));
 const seg=(l,m)=>{const d=sub(m,l),u=Math.max(0,Math.min(1,dot(sub(p,l),d)/dot(d,d)));return norm(sub(p,add(l,mul(d,u))));};
 return Math.min(seg(x,y),seg(y,z),seg(z,x));
}
function solidDistance(b,p){
 const rel=sub(p,b.c);if(b.axes.every((n,i)=>Math.abs(dot(n,rel))<=b.h[i]))return 0;
 const face=(axis,sign)=>{const [i,j]=[0,1,2].filter(n=>n!==axis),c=add(b.c,mul(b.axes[axis],sign*b.h[axis])),v=(a,z)=>add(c,add(mul(b.axes[i],a*b.h[i]),mul(b.axes[j],z*b.h[j]))),x=v(-1,-1),y=v(1,-1),z=v(1,1),w=v(-1,1);return Math.min(triangleDist(p,x,y,z),triangleDist(p,x,z,w));};
 return Math.min(...[0,1,2].flatMap(i=>[-1,1].map(sign=>face(i,sign))));
}
test('independent triangle/face distance and constructive extremal arrival regions on 500 rotated solids',()=>{
 const r=rand(82731);let cnt={reject:0,clear:0,unknown:0};
 for(let i=0;i<500;i++){
  const b=box([0,0,0],[.025+.17*r(),.02+.09*r(),.02+.05*r()],rotation((r()-.5)*7,(r()-.5)*2,(r()-.5)*2));
  const c=[(r()-.5)*.5,(r()-.5)*.35,(r()-.5)*.25],U=i%2===0?.12*r():0,R=.015+.11*r(),d=solidDistance(b,c),rel=sub(c,b.c),faces=b.axes.flatMap((n,k)=>[-1,1].map(s=>({n:mul(n,s),clear:b.h[k]-dot(mul(n,s),rel)}))).sort((x,y)=>x.clear-y.clear);
  // Extreme sphere-center directions: nearest face normal inside,
  // supporting normal at closest point on the box outside. Add random
  // directions to exercise the entire uncertainty ball.
  let ds=[];for(let j=0;j<30;j++){let z=2*r()-1,t=2*Math.PI*r(),v=[Math.sqrt(1-z*z)*Math.cos(t),Math.sqrt(1-z*z)*Math.sin(t),z];ds.push(solidDistance(b,add(c,mul(v,U))));}
  // Compute closest point independently by a ray toward the projected
  // box surface via active face normal projection. Verify the point
  // distance using triangle oracle before applying extremal witnesses.
  if(d>1e-12){
   let proj=c;for(const pl of faces)if(pl.clear<0)proj=add(proj,mul(pl.n,pl.clear));
   assert.ok(Math.abs(norm(sub(c,proj))-d)<1e-9);
   const v=unit(sub(c,proj));ds.push(solidDistance(b,add(c,mul(v,U))),solidDistance(b,add(c,mul(v,-Math.min(U,d)))));
  }else{ds.push(solidDistance(b,add(c,mul(faces[0].n,U))),0);}
  const max=Math.max(...ds,d),min=Math.min(...ds,d),expected=max<R-EPS?'reject':min>R+EPS?'clear':'unknown',q=a.ballStatus(b,{c,radius:R,uncertainty:U},work());
  assert.equal(q,expected,`${i} ${min} ${max}`);cnt[q]++;
 }
 assert.ok(cnt.reject>=30&&cnt.clear>=80&&cnt.unknown>=10,JSON.stringify(cnt));
});
test('reflect and rigid-transform the complete endpoint, including terrain plane',()=>{
 const f=base();const R=rotation(.71,-.53,.26),shift=[6,-3,2],V=x=>apply(R,[-x[0],x[1],x[2]]),P=x=>add(V(x),shift);
 for(const ball of [[.8,.5,.2],[.16,0,.03],[.2,0,.03]]){
  f.ball.c=ball;const q={...f,feet:f.feet.map(p=>p.map(b=>box(P(b.c),b.h,b.axes.map(V)))),groundPoint:P(f.groundPoint),groundNormal:V(f.groundNormal),ball:{...f.ball,c:P(ball)}};
  all(q,result(f));
 }
});
test('adversarial near-parallel cross axes do not force an ambiguous rejection',()=>{
 const x=box([0,0,0],[.1,.02,.03]);
 for(const angle of [1e-14,1e-10,1e-8]){const y=box([.200000001,0,0],[.1,.02,.03],rotation(angle));
 for(const analytic of [false,true])for(const early of [false,true])for(const shortcut of [false,true])assert.equal(a.sat(x,y,work(),{analytic,early,shortcut}),'unknown');}
});
for(let family=0;family<2;family++)for(let i=0;i<10;i++)test(`all candidate outcomes/priority match exhaustive mode0 for family ${family}, fixture ${i}`,()=>{
 let rec={seed:41311+i*7919+family*123411,index:i,family};
 for(let mode=1;mode<=4;mode++){const q=a.evaluate({mode},rec);assert.ok(q.ok,JSON.stringify(q.rows.filter(x=>x.mismatch)));assert.equal(q.falseReject,0);assert.equal(q.falseClear,0);}
});
