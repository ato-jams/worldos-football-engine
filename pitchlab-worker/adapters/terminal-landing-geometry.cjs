'use strict';
// Public artificial terminal OBB union geometry. No continuous path,
// full-body reach, force, gravity response, or biological claims.
const T=2e-8, A=1e-11, vec=v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite)&&Math.hypot(...v)<1e4;
const add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]),mul=(a,k)=>a.map(v=>v*k),dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),norm=a=>Math.hypot(...a),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],unit=a=>mul(a,1/norm(a)),basis=[[1,0,0],[0,1,0],[0,0,1]];
const work=()=>({dot:0,corners:0,axes:0,ballTests:0,footPairs:0,shortcuts:0,exactCalls:0});
const D=(x,y,w)=>{w.dot++;return dot(x,y);};
function validBox(b){return b&&vec(b.c)&&Array.isArray(b.axes)&&b.axes.length===3&&b.axes.every(vec)&&b.axes.every(a=>Math.abs(norm(a)-1)<1e-10)&&b.axes.every((a,i)=>b.axes.every((z,j)=>i===j||Math.abs(dot(a,z))<1e-10))&&Math.abs(Math.abs(dot(cross(b.axes[0],b.axes[1]),b.axes[2]))-1)<1e-10&&vec(b.h)&&b.h.every(x=>x>=1e-4&&x<=5);}
function prepare(f){
 if(!f||![f.knownTerminalPose,f.knownSimultaneousState,f.knownArrivalRegion,f.fixedPieceGeometry,f.planarFullSoleRequired].every(v=>v===true)||!Array.isArray(f.feet)||f.feet.length!==2||!f.feet.every(p=>Array.isArray(p)&&p.length>=1&&p.length<=4&&p.every(validBox))||!Number.isInteger(f.soleIndex)||f.soleIndex<0||f.soleIndex>=f.feet[0].length||!vec(f.groundNormal)||Math.abs(norm(f.groundNormal)-1)>1e-10||!vec(f.groundPoint)||!Number.isFinite(f.angleCos)||f.angleCos<0||f.angleCos>1||!Number.isFinite(f.floorBand)||f.floorBand<0||f.floorBand>.5||!f.ball||!vec(f.ball.c)||!Number.isFinite(f.ball.radius)||f.ball.radius<=1e-4||f.ball.radius>5||!Number.isFinite(f.ball.uncertainty)||f.ball.uncertainty<0||f.ball.uncertainty>5)return null;
 // Translate to ground reference. The orthonormal axes may be mirrored.
 return {...f,groundPoint:[0,0,0],feet:f.feet.map(p=>p.map(b=>({...b,c:sub(b.c,f.groundPoint)}))),ball:{...f.ball,c:sub(f.ball.c,f.groundPoint)}};
}
function corners(b,w,sole=false){const out=[];for(const i of [-1,1])for(const j of [-1,1])for(const k of sole?[-1]:[-1,1]){w.corners++;out.push(add(b.c,add(mul(b.axes[0],b.h[0]*i),add(mul(b.axes[1],b.h[1]*j),mul(b.axes[2],b.h[2]*k)))));}return out;}
function interval(b,a,w){let d=D(b.c,a,w),r=b.axes.reduce((s,k,i)=>s+Math.abs(D(k,a,w))*b.h[i],0);return [d-r,d+r];}
function floorStatus(f,w,analytic=false){
 const b=f.feet[0][f.soleIndex],n=f.groundNormal,normal=D(b.axes[2],n,w)-f.angleCos;
 // Positive is on required side of each explicit constraint.
 let down,up;
 if(analytic){const p=add(b.c,mul(b.axes[2],-b.h[2])),d=D(p,n,w),r=Math.abs(D(b.axes[0],n,w))*b.h[0]+Math.abs(D(b.axes[1],n,w))*b.h[1];down=d-r;up=d+r;}
 else {const y=corners(b,w,true).map(p=>D(p,n,w));down=Math.min(...y);up=Math.max(...y);}
 let floorMin=Infinity;
 for(const foot of f.feet)for(const piece of foot){const lo=analytic?interval(piece,n,w)[0]:Math.min(...corners(piece,w).map(p=>D(p,n,w)));floorMin=Math.min(floorMin,lo);}
 // Terrain contact is intended: a sole exactly on its plane is clear
 // if the explicit band has margin. Other pieces may touch terrain.
 // Strict violation beyond tolerance is rejected; boundary stays unknown.
 const margins=[normal,down+f.floorBand,f.floorBand-up,floorMin+f.floorBand];
 if(margins.some(x=>x < -T))return 'reject';
 return margins.some(x=>x<=T)?'unknown':'clear';
}
// Exact min/max distance from an uncertain center ball to a rectangular
// solid. Outside, move radially away from closest point to attain d+u;
// inside, the distance to the nearest face is the largest centered
// inscribed ball, so max(0,u-faceClearance) is both bound and witness.
function ballStatus(b,s,w){w.ballTests++;const d=sub(s.c,b.c),q=b.axes.map(a=>Math.abs(D(d,a,w))),outside=q.map((x,i)=>Math.max(0,x-b.h[i])),dist=norm(outside),inside=q.every((x,i)=>x<=b.h[i]),maxD=inside?Math.max(0,s.uncertainty-Math.min(...q.map((x,i)=>b.h[i]-x))):dist+s.uncertainty,minD=Math.max(0,dist-s.uncertainty);
 if(maxD<s.radius-T)return 'reject'; // every admissible center penetrates this piece.
 if(minD>s.radius+T)return 'clear'; // every admissible center clear of this piece.
 return 'unknown'; // mixed arrival, boundary, or numerical uncertainty
}
function insideWitness(a,b,w){
 const d=sub(a.c,b.c),q=b.axes.map(n=>Math.abs(D(d,n,w)));
 return q.every((x,i)=>x<b.h[i]-T); // center of full dimensional A strictly inside B.
}
function positiveWitness(a,b,w){return norm(sub(a.c,b.c))<Math.min(...a.h)+Math.min(...b.h)-T||insideWitness(a,b,w)||insideWitness(b,a,w);}
function aabbSeparated(a,b,w){
 for(const axis of basis){const x=interval(a,axis,w),y=interval(b,axis,w);if(x[1]<y[0]-T||y[1]<x[0]-T)return true;}return false;
}
function sat(a,b,w,{analytic=false,early=false,shortcut=false}={}){
 w.footPairs++;
 if(shortcut&&positiveWitness(a,b,w)){w.shortcuts++;return 'reject';}
 if(shortcut&&aabbSeparated(a,b,w)){w.shortcuts++;return 'clear';}
 w.exactCalls++;
 const axes=[...a.axes,...b.axes],ambiguous=[];
 for(const x of a.axes)for(const y of b.axes){const z=cross(x,y),l=norm(z);if(l===0)continue;if(l<A){ambiguous.push(l);continue;}axes.push(mul(z,1/l));}
 const ca=analytic?null:corners(a,w),cb=analytic?null:corners(b,w),mid=sub(b.c,a.c);
 let gap=-Infinity;
 for(const u of axes){w.axes++;
  let g;if(analytic){const radius=k=>k.axes.reduce((s,n,i)=>s+Math.abs(D(n,u,w))*k.h[i],0);g=Math.abs(D(mid,u,w))-radius(a)-radius(b);}
  else {const x=ca.map(p=>D(p,u,w)),y=cb.map(p=>D(p,u,w));g=Math.max(Math.min(...y)-Math.max(...x),Math.min(...x)-Math.max(...y));}
  gap=Math.max(gap,g);if(early&&gap>T)return 'clear';
 }
 if(gap>T)return 'clear';
 // Near-parallel uncertain cross axes cannot establish penetration by
 // themselves. Independent strict interior witness can prove it anyway.
 if(gap < -T&&(!ambiguous.length||positiveWitness(a,b,w)))return 'reject';
 return 'unknown';
}
const allStatus=xs=>xs.includes('reject')?'reject':xs.includes('unknown')?'unknown':'clear';
function check(f,mode=0){
 const w=work(),c=prepare(f);if(!c||![0,1,2,3,4].includes(mode))return {kind:'unknown',reason:'unknown-model-premise',work:w};
 const analytic=mode===2||mode===3||mode===4,early=mode===1||mode===3||mode===4,shortcut=mode===4;
 const floor=floorStatus(c,w,analytic),balls=[],feet=[];
 // Canonical rejection order floor, ball, inter-foot. Early exit never
 // turns a rejected/unknown endpoint into admissible. A no-rejection
 // result means these terminal guards only, not physical motion.
 if(early&&floor==='reject'){w.shortcuts++;return {kind:'reject',reason:'floor-pose',work:w};}
 for(const p of c.feet)for(const b of p){const v=ballStatus(b,c.ball,w);balls.push(v);if(early&&v==='reject'&&floor!=='reject'){w.shortcuts++;return {kind:'reject',reason:'arrival-ball-overlap',work:w};}}
 const ball=allStatus(balls);
 for(const a of c.feet[0])for(const b of c.feet[1]){const v=sat(a,b,w,{analytic,early,shortcut});feet.push(v);if(early&&v==='reject'&&floor!=='reject'&&ball!=='reject'){w.shortcuts++;return {kind:'reject',reason:'inter-foot-overlap',work:w};}}
 const foot=allStatus(feet);const items=[[floor,'floor-pose'],[ball,'arrival-ball-overlap'],[foot,'inter-foot-overlap']];
 const r=items.find(([v])=>v==='reject')??items.find(([v])=>v==='unknown');
 return {kind:r?r[0]:'clear',reason:r?r[1]:'terminal-guards-clear',work:w};
}
const box=(c,h,axes=basis)=>({c:c.slice(),h:h.slice(),axes:axes.map(v=>v.slice())});
function rotation(yaw=0,pitch=0,roll=0){
 const c=Math.cos(yaw),s=Math.sin(yaw),p=Math.cos(pitch),q=Math.sin(pitch),u=Math.cos(roll),v=Math.sin(roll);
 return [[c*p,s*p,-q],[-s*u+c*q*v,c*u+s*q*v,p*v],[s*v+c*q*u,-c*v+s*q*u,p*u]];
}
const apply=(R,v)=>R.reduce((s,a,i)=>add(s,mul(a,v[i])),[0,0,0]);
function rng(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function fixture(rec,view){
 const r=rng((rec.seed+Math.imul(view+1,59113))>>>0),hold=rec.family===1,shape=hold?3:2;
 // Artificial units and geometry; deliberately varied aspect ratios.
 const h=[.09+.08*r(),.025+.025*r(),.025+.025*r()],k=[.08+.11*r(),.025+.03*r(),.025+.025*r()],x=(r()-.5)*.1,yaw=(r()-.5)*Math.PI,heel=rotation(yaw),opp=rotation(yaw+.2*(r()-.5));
 let a=box([x,0,h[2]],h,heel),b=box([x+.45,.03,k[2]],k,opp),ball={c:[x+.8,.4,.18],radius:.05+.035*r(),uncertainty:0};
 const put=o=>{if(o.a)a=o.a;if(o.b)b=o.b;if(o.ball)ball={...ball,...o.ball};};
 let f={knownTerminalPose:true,knownSimultaneousState:true,knownArrivalRegion:true,fixedPieceGeometry:true,planarFullSoleRequired:true,feet:null,soleIndex:0,groundNormal:[0,0,1],groundPoint:[0,0,0],angleCos:Math.cos(.06),floorBand:.002,ball:null};
 if(view===0){} // clear
 if(view===1)put({ball:{c:a.c,radius:.035}});
 if(view===2)put({b:box(add(a.c,[.008,0,k[2]-h[2]]),k,opp)});
 if(view===3)put({a:box([x,0,h[2]],h,rotation(yaw,.4,0))});
 if(view===4)put({a:box([x,0,h[2]+.03],h,heel)});
 if(view===5)put({a:box([x,0,h[2]-.04],h,heel)});
 if(view===6)put({ball:{c:add(a.c,mul(a.axes[0],h[0]+ball.radius)),uncertainty:0}});
 if(view===7)put({ball:{c:add(a.c,mul(a.axes[0],h[0]+ball.radius*.5)),uncertainty:ball.radius*.75}});
 if(view===8)put({ball:{c:a.c,uncertainty:ball.radius*.25}});
 if(view===9){a=box([0,0,.03],[.10,.04,.03]);b=box([0,.08,.03],[.1,.04,.03]);}
 if(view===10){a=box([0,0,.03],[.10,.04,.03]);b=box([0,.07999,.03],[.1,.04,.03]);}
 if(view===11){a=box([0,0,.03],[.10,.04,.03]);b=box([0,.08001,.03],[.1,.04,.03]);}
 if(view===12)put({ball:{c:add(a.c,mul(a.axes[0],h[0]+ball.radius+T/2)),uncertainty:0}});
 if(view===13)put({b:box([x+.25*r(),.10*r(),k[2]],k,rotation(yaw+Math.PI*.49))});
 if(view===14)f.knownArrivalRegion=false;
 if(view===15)f.planarFullSoleRequired=false;
 if(view===16)put({b:box([x+.35,.1,k[2]-.015],k,opp)});
 if(view===17)put({ball:{c:add(a.c,[0,0,.12]),uncertainty:.12}});
 if(view===18)put({b:box([x+.05,.03,k[2]],k,rotation(yaw+1e-13))});
 if(view===19)put({ball:{c:add(b.c,mul(b.axes[0],k[0]+ball.radius*.1)),uncertainty:ball.radius*.01}});
 if(view===20)put({a:box([x,0,h[2]],h,rotation(yaw,.06,0))});
 if(view===21)put({ball:{c:add(a.c,mul(a.axes[0],h[0]+ball.radius*1.1)),uncertainty:ball.radius*.05}});
 if(view===22)f.knownSimultaneousState=false;
 if(view===23)put({b:box([x+(.3*r()),(.12*r()),k[2]],k,rotation(yaw+(r()-.5)*Math.PI))});
 const variedPieces=p=>Array.from({length:shape},(_,i)=>{
  if(i===0)return p;
  // Additional toe/heel convex pieces with compatible ground location.
  // Keep explicit sole face index=0. No real anatomy implied.
  const off=(i===1?.045:-.04),ch=[p.h[0]*.35,p.h[1]*(.55+.1*r()),p.h[2]*(.65+.1*r())];
  // Place upper piece above main center, avoiding independent floor issues.
  return box(add(p.c,add(mul(p.axes[0],off),mul(p.axes[2],p.h[2]*.25))),ch,p.axes);
 });
 f.feet=[variedPieces(a),variedPieces(b)];f.ball=ball;
 // Rigid transform with optional reflection, including ground frame.
 const R=rotation((r()-.5)*Math.PI,(r()-.5)*.7,(r()-.5)*.7),sign=rec.index%2?-1:1,shift=[10*(r()-.5),10*(r()-.5),10*(r()-.5)],V=v=>apply(R,[sign*v[0],v[1],v[2]]),P=v=>add(V(v),shift);
 f={...f,feet:f.feet.map(foot=>foot.map(p=>box(P(p.c),p.h,p.axes.map(V)))),groundNormal:V(f.groundNormal),groundPoint:P(f.groundPoint),ball:{...f.ball,c:P(f.ball.c)}};return f;
}
const cost=w=>w.dot+w.corners+w.axes+w.ballTests+w.footPairs; // equal-unit proxy; not FLOPs.
function evaluate({mode},rec){
 if(![0,1,2,3,4].includes(mode)||!Number.isSafeInteger(rec.seed)||!Number.isInteger(rec.index)||![0,1].includes(rec.family))return {ok:false,loss:1e9};
 const rows=Array.from({length:24},(_,view)=>{const f=fixture(rec,view),ref=check(f,0),q=mode?check(f,mode):ref;return {view,oracle:ref.kind,result:q.kind,oracleReason:ref.reason,reason:q.reason,falseReject:Number(q.kind==='reject'&&ref.kind!=='reject'),falseClear:Number(q.kind==='clear'&&ref.kind!=='clear'),mismatch:Number(q.kind!==ref.kind||q.reason!==ref.reason),oracleWork:ref.work,trialWork:q.work};});
 const sum=k=>rows.reduce((s,v)=>s+v[k],0),w=(side,k)=>rows.reduce((s,v)=>s+v[side][k],0),c=side=>rows.reduce((s,v)=>s+cost(v[side]),0);
 return {ok:sum('mismatch')===0,loss:c('trialWork')/Math.max(1,c('oracleWork')),views:rows.length,falseReject:sum('falseReject'),falseClear:sum('falseClear'),mismatches:sum('mismatch'),workProxy:c('trialWork'),referenceWorkProxy:c('oracleWork'),...Object.fromEntries(Object.keys(work()).flatMap(k=>[[k,w('trialWork',k)],['reference'+k[0].toUpperCase()+k.slice(1),w('oracleWork',k)]])),rows};
}
module.exports={check,evaluate,prepare,fixture,work,sat,ballStatus,floorStatus,box,rotation,cost,dot,cross,add,sub,mul,norm,apply};
