'use strict';
// Independent generic scalar relative-coordinate exercise, not a game planner.
// The scalar is a certified signed projection with a bound on its own
// acceleration, NOT an arbitrary moving nearest-feature distance.
const EPS=1e-12, LIMIT=0.15, CLEAR=2e-9, SPEED=5, ACC=35, JERK=1000;
const finite=Number.isFinite;
function fixture(c){
  let x=c.seed>>>0;
  const r=()=>((x=Math.imul(1664525,x)+1013904223>>>0)/4294967296);
  let g=10**(-6+4*r()),v=(r()-.5)*.4,a=(r()-.5)*24;
  // Holdout has a new seed, velocity/acceleration/clearance scale, grid clock.
  const hz=c.family===1?[400,500,600][c.index%3]:480;
  if(c.family===1){g=10**(-6.7+4.7*r());v=(r()-.5)*.6;a=(r()-.5)*44;}
  let scope=true;
  if(c.scenario==='near-stop'){v=-.02-r()*.14;g=CLEAR+v*v/(2*ACC)+(r()-.5)*1e-11;}
  if(c.scenario==='opening'){v=Math.abs(v);a=(r()-.5)*8;}
  if(c.scenario==='ill-domain'){scope=false;}
  if(c.scenario==='initial-gap'){g=-r()*.002;}
  if(c.scenario==='initial-acc'){a=ACC+r();}
  if(c.scenario==='zero-v'){v=0;}
  if(c.scenario==='boundary'){g=CLEAR;v=Math.abs(v);}
  return {scope,g,v,a,hz};
}
function pvaBernstein(p0,v0,a0,p1,v1,a1,T){
  // Hermite PVA constraints; exact normalized quintic control points.
  return [p0,p0+v0*T/5,p0+2*v0*T/5+a0*T*T/20,p1-2*v1*T/5+a1*T*T/20,p1-v1*T/5,p1];
}
const derivative=(b,T)=>b.slice(1).map((x,i)=>(x-b[i])*(b.length-1)/T);
function split(b,w){
  let a=b.slice(),l=[a[0]],r=[a.at(-1)];
  while(a.length>1){
    a=a.slice(1).map((x,i)=>{w.lerps++;return (x+a[i])/2;});
    l.push(a[0]);r.unshift(a.at(-1));
  }
  return [l,r];
}
function bounds(b,lo,hi,w,d=0){
  w.intervalTests++;
  if(b.every(x=>x>=lo&&x<=hi))return true;
  if(b[0]<lo||b[0]>hi||b.at(-1)<lo||b.at(-1)>hi||d===7)return false;
  const [a,c]=split(b,w);
  return bounds(a,lo,hi,w,d+1)&&bounds(c,lo,hi,w,d+1);
}
function necessaryReason(f){
  // Safely prune only a strict impossibility witness. Because terminal velocity
  // is nonnegative and |g''|<=ACC, if v<0 there is a first zero-velocity time
  // after -v/ACC, and the displacement by that time is <= -v²/(2 ACC).
  // Margin and the same coordinate/cap must be guaranteed by the caller.
  if(f.g<CLEAR-EPS||f.g>LIMIT+EPS||Math.abs(f.v)>SPEED+EPS||Math.abs(f.a)>ACC+EPS)return 'initial-guard';
  if(f.v<0&&f.g-f.v*f.v/(2*ACC)<CLEAR-EPS)return 'cannot-brake-before-clearance';
  return null;
}
function search(f,mode){
  const w={candidates:0,intervalTests:0,lerps:0,prechecks:0};
  const stop=(state,reason,pick=null)=>({state,reason,pick,w});
  if(!f.scope||![f.g,f.v,f.a,f.hz].every(finite)||f.hz<=0||![0,1].includes(mode))return stop('unknown','unsupported-relative-coordinate');
  if(mode){w.prechecks++;const reason=necessaryReason(f);if(reason)return stop('none',reason);}
  for(let tick=8;tick<=96;tick+=4){
    const T=tick/f.hz;
    for(const g1 of [.004,.008,.016,.024,.04])for(const v1 of [0,.05,.1]){
      w.candidates++;
      const B=pvaBernstein(f.g,f.v,f.a,g1,v1,0,T),V=derivative(B,T),A=derivative(V,T),J=derivative(A,T);
      if(bounds(B,CLEAR,LIMIT,w)&&bounds(V,-SPEED,SPEED,w)&&bounds(A,-ACC,ACC,w)&&bounds(J,-JERK,JERK,w))return stop('found','certified-scalar-prefix',{tick,T,g1,v1});
    }
  }
  return stop('none','finite-search-exhausted');
}
// Independent power basis generated from the six PVA constraints, not by
// converting Bernstein controls. Exact critical times are isolated by
// derivative-root monotonic partitioning. Tangencies are included as roots
// of derivatives; near-multiple roots within 1e-11 are retained.
const evalp=(a,t)=>a.reduceRight((v,x)=>v*t+x,0);
const dp=a=>a.slice(1).map((x,i)=>x*(i+1));
function roots01(c){
  const q=c.slice();while(q.length>1&&Math.abs(q.at(-1))<1e-14)q.pop();
  if(q.length<=1)return [];
  if(q.length===2){const r=-q[0]/q[1];return r>0&&r<1?[r]:[];}
  const z=[0,...roots01(dp(q)),1],out=[];
  for(const u of z.slice(1,-1))if(Math.abs(evalp(q,u))<=1e-11)out.push(u);
  for(let i=0;i<z.length-1;i++){
    let lo=z[i],hi=z[i+1],fl=evalp(q,lo),fh=evalp(q,hi);
    if(!finite(fl+fh)||fl*fh>=0)continue;
    for(let it=0;it<56;it++){
      const m=(lo+hi)/2,fm=evalp(q,m);
      if(fm===0){lo=hi=m;break;}
      if(fm*fl>0){lo=m;fl=fm;}else hi=m;
    }
    out.push((lo+hi)/2);
  }
  return out.sort((a,b)=>a-b).filter((x,i,v)=>x>0&&x<1&&(i===0||x-v[i-1]>1e-10));
}
function range(c){const v=[0,...roots01(dp(c)),1].map(u=>evalp(c,u));return [Math.min(...v),Math.max(...v)];}
function oracle(f,pick){
  if(!pick)return {ok:true,maxResidual:0,minGap:null};
  const {T,g1,v1}=pick,D=g1-f.g,Q=f.v*T,R=f.a*T*T,W=v1*T;
  const p=[f.g,Q,R/2,10*D-6*Q-1.5*R-4*W,-15*D+8*Q+1.5*R+7*W,6*D-3*Q-.5*R-3*W];
  const v=dp(p).map(x=>x/T),a=dp(v).map(x=>x/T),j=dp(a).map(x=>x/T);
  const [glo,ghi]=range(p),[vlo,vhi]=range(v),[alo,ahi]=range(a),[jlo,jhi]=range(j);
  const endpoint=Math.max(Math.abs(evalp(p,0)-f.g),Math.abs(evalp(v,0)-f.v),Math.abs(evalp(a,0)-f.a),Math.abs(evalp(p,1)-g1),Math.abs(evalp(v,1)-v1),Math.abs(evalp(a,1)));
  const maxResidual=Math.max(0,CLEAR-glo,ghi-LIMIT,-SPEED-vlo,vhi-SPEED,-ACC-alo,ahi-ACC,-JERK-jlo,jhi-JERK,endpoint);
  return {ok:maxResidual<=1e-8,minGap:glo,maxResidual};
}
function evaluate(profile,c){
  const f=fixture(c),baseline=search(f,0),result=profile.mode===0?baseline:search(f,profile.mode);
  const refs=[oracle(f,baseline.pick),oracle(f,result.pick)];
  const parity=baseline.state===result.state&&JSON.stringify(baseline.pick)===JSON.stringify(result.pick);
  const falseReject=baseline.state==='found'&&result.state!=='found',falseAccept=baseline.state!=='found'&&result.state==='found';
  const ok=parity&&refs.every(x=>x.ok)&&!falseReject&&!falseAccept;
  return {ok,loss:result.w.candidates,scope:f.scope,state:result.state,reason:result.reason,pick:result.pick,
    baselineCandidates:baseline.w.candidates,candidates:result.w.candidates,prechecks:result.w.prechecks,
    intervalTests:result.w.intervalTests,lerps:result.w.lerps,oracleGap:refs[1].minGap,
    oracleResidual:Math.max(...refs.map(x=>x.maxResidual)),falseReject:+falseReject,falseAccept:+falseAccept,mismatch:+!parity};
}
module.exports={fixture,pvaBernstein,derivative,bounds,necessaryReason,search,oracle,evaluate,constants:{EPS,LIMIT,CLEAR,SPEED,ACC,JERK}};
