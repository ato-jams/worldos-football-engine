'use strict';

// Independent artificial 1D free-point trajectory; no person, recording,
// private source or empirical limit. This is an admissible prefilter for a
// finite duration search, not a claim of whole-leg or contact feasibility.
function valid(f) {
  return ['dx','v0','v1','a0','a1','cap'].every(k=>Number.isFinite(f[k]))&&
    f.cap>0&&Array.isArray(f.T)&&f.T.length>0&&f.T.length<=100&&
    f.T.every((t,i)=>Number.isFinite(t)&&t>0&&(!i||t>f.T[i-1]));
}
function epsilon(f) { return 1e-9*(1+f.cap+Math.abs(f.v0)+Math.abs(f.v1)+Math.abs(f.dx)); }
function prune(f,T,mode) {
  if(mode===0)return false;
  const e=epsilon(f),A=f.cap+e,dv=Math.abs(f.v1-f.v0);
  if(dv>A*T+e)return true;
  // For |a|<=A, achievable displacement from average endpoint velocity
  // is at most (A*T*T - dv*dv/A)/4. Derive by integrating the
  // piecewise-linear upper/lower velocity cones from both endpoints.
  // Ignoring dv gives a looser necessary condition. The slack is
  // intentionally conservative; inconclusive cases go to exact checks.
  const reach=(A*T*T-(mode===2?dv*dv/A:0))/4;
  const discrepancy=Math.abs(f.dx-(f.v0+f.v1)*T/2);
  return discrepancy>Math.max(0,reach)+e*(1+T);
}
function exact(f,T) {
  const c1=T*f.v0,c2=.5*T*T*f.a0;
  const P=f.dx-c1-c2,V=T*f.v1-c1-2*c2,B=T*T*f.a1-2*c2;
  const c3=10*P-4*V+B/2,c4=-15*P+7*V-B,c5=6*P-3*V+B/2;
  const x=u=>u*(c1+u*(c2+u*(c3+u*(c4+u*c5))));
  const v=u=>(c1+u*(2*c2+u*(3*c3+u*(4*c4+u*5*c5))))/T;
  const a=u=>(2*c2+u*(6*c3+u*(12*c4+u*20*c5)))/(T*T);
  // All continuous accel extrema occur at boundaries or roots of jerk.
  // Scale coefficients before solving, and use stable quadratic roots.
  const A=60*c5,D=24*c4,C=6*c3;
  const scale=Math.max(Math.abs(A),Math.abs(D),Math.abs(C));
  const roots=[0,1];
  if(scale>0){
    const aa=A/scale,bb=D/scale,cc=C/scale;
    if(aa===0){if(bb!==0)roots.push(-cc/bb);}
    else {
      const disc=bb*bb-4*aa*cc;
      if(disc>=0){
        const q=-.5*(bb+(bb>=0?1:-1)*Math.sqrt(disc));
        if(q===0)roots.push(-bb/(2*aa));
        else roots.push(q/aa,cc/q);
      }
    }
  }
  const peak=Math.max(...roots.filter(u=>u>=0&&u<=1).map(u=>Math.abs(a(u))));
  const residual=Math.max(Math.abs(x(0)),Math.abs(x(1)-f.dx),
    Math.abs(v(0)-f.v0),Math.abs(v(1)-f.v1),
    Math.abs(a(0)-f.a0),Math.abs(a(1)-f.a1));
  return {ok:Number.isFinite(peak)&&Number.isFinite(residual)&&
    residual<=epsilon(f)&&peak<=f.cap+epsilon(f),peak,residual};
}
function search(f,mode){
  let calls=0;
  const feasible=f.T.map(T=>{
    if(prune(f,T,mode))return false;
    calls++;
    return exact(f,T).ok;
  });
  const index=feasible.indexOf(true);
  return {calls,feasible,index,selected:index<0?null:f.T[index]};
}
function evaluate({mode},f) {
  if(!valid(f)||![0,1,2].includes(mode))return {ok:false,loss:1e9};
  const baseline=search(f,0),trial=search(f,mode);
  const ok=trial.calls<=baseline.calls&&trial.index===baseline.index&&
    trial.feasible.every((v,i)=>v===baseline.feasible[i]);
  return {ok,loss:trial.calls,pruned:f.T.length-trial.calls,
    feasible:trial.feasible,selected:trial.selected};
}
module.exports={evaluate,exact,prune,search};
