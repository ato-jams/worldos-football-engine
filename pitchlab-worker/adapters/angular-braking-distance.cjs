'use strict';
// Artificial scalar unwrapped angle and finite discrete slew bounds only.
// No body/contact model, game source or human-measured limits.
const EPS=1e-8,ROUND=64*Number.EPSILON;
function valid(f){
 return f&&Number.isInteger(f.steps)&&f.steps>=1&&f.steps<=4096&&
 [f.theta,f.omega,f.alpha,f.dt,f.lo,f.hi,f.target].every(Number.isFinite)&&
 f.dt>=1e-4&&f.dt<=.1&&f.alpha>=0&&f.alpha<=1e5&&Math.abs(f.omega)<=100&&
 Math.abs(f.target)<=1e4&&Math.max(Math.abs(f.theta),Math.abs(f.lo),Math.abs(f.hi))<=1e5&&
 f.lo<f.hi&&typeof f.targetKind==='string'&&['constant','alternating','brake-then-target'].includes(f.targetKind);
}
function angleTol(f){return EPS*Math.max(1,Math.abs(f.lo),Math.abs(f.hi),Math.abs(f.theta));}
function premises(f){return f.fixedClock===true&&f.fixedHorizon===true&&f.sameActualState===true&&f.slewBoundKnown===true&&f.semiImplicit===true&&f.unwrapped===true&&f.fixedInterval===true;}
function requiredExcursion(v,h,dt,steps){
 if(v<=0)return {distance:0,positiveSteps:0};
 if(h===0)return {distance:dt*steps*v,positiveSteps:steps};
 // Include a possible zero terminal term. The floor is safe at a tie:
 // the adjacent arithmetic series sums differ by that zero/tiny term.
 const m=Math.min(steps,Math.max(0,Math.floor(v/h)));
 return {distance:Math.max(0,dt*m*(v-(m+1)*h/2)),positiveSteps:m};
}
function certify(f,mode=2){
 if(![0,1,2].includes(mode)||mode===0||!valid(f))return {kind:'exact',reason:'not-screened',distance:0,positiveSteps:0};
 if(!premises(f))return {kind:'exact',reason:'unknown-premise',distance:0,positiveSteps:0};
 const tol=angleTol(f),sgn=Math.sign(f.omega),v=Math.abs(f.omega),h=f.alpha*f.dt,steps=mode===1?1:f.steps;
 if(Math.max(f.lo-f.theta,f.theta-f.hi)>tol+ROUND*(1+Math.abs(f.theta)+Math.abs(f.lo)+Math.abs(f.hi)))return {kind:'reject',reason:'initial-angle',distance:0,positiveSteps:0};
 // Conservative inward-biased witness. Expand the possible braking slew
 // and reduce outward speed to account for rounding; require a separate
 // scale- and horizon-aware margin before rejecting.
 const allowance=ROUND*Math.max(1,v,h,Math.abs(f.target));
 const reduced=Math.max(0,v-allowance),expanded=h+allowance;
 const {distance,positiveSteps}=requiredExcursion(reduced,expanded,f.dt,steps);
 const available=sgn>0?f.hi-f.theta:sgn<0?f.theta-f.lo:Infinity;
 const margin=tol+ROUND*(1+f.steps)*(1+Math.abs(f.theta)+Math.abs(f.lo)+Math.abs(f.hi)+distance);
 if(sgn!==0&&distance>available+margin)return {kind:'reject',reason:'unavoidable-braking-overshoot',distance,positiveSteps};
 return {kind:'exact',reason:'inconclusive',distance,positiveSteps};
}
// Independent candidate exact oracle. Integrates the documented explicit
// angular-rate slew update and semi-implicit position step; no call to the
// necessary bound or its arithmetic sum. Checks the full finite horizon.
function exact(f){
 if(!valid(f))return {kind:'unknown',samples:0,minTheta:0,maxTheta:0,endTheta:0,endOmega:0};
 let x=f.theta,w=f.omega,minTheta=x,maxTheta=x;
 for(let j=1;j<=f.steps;j++){
  const target=f.targetKind==='alternating'?(j%2===0?-f.target:f.target):f.targetKind==='brake-then-target'&&j<=Math.floor(f.steps/3)?0:f.target;
  const maxChange=f.alpha*f.dt,want=target-w;
  // Deliberately independent branching rather than the certificate.
  w+=want>maxChange?maxChange:want<-maxChange?-maxChange:want;
  x+=w*f.dt;minTheta=Math.min(minTheta,x);maxTheta=Math.max(maxTheta,x);
 }
 const tol=angleTol(f);
 const signedViolation=Math.max(f.lo-minTheta,maxTheta-f.hi);
 const kind=![x,w,minTheta,maxTheta].every(Number.isFinite)?'unknown':signedViolation>tol?'reject':signedViolation>=-tol?'unknown':'pass';
 return {kind,samples:f.steps,minTheta,maxTheta,endTheta:x,endOmega:w,signedViolation};
}
function pipeline(f,mode){
 const cert=certify(f,mode);
 if(cert.kind==='reject')return {kind:'reject',actualCalls:0,samples:0,cert};
 const result=exact(f);return {...result,actualCalls:1,cert};
}
// Diagnostic ONLY: continuous constant-deceleration distance, wrongly used
// as a lower bound on this discrete update. This is not an eligible profile.
function continuousComparison(f){
 if(!valid(f)||!premises(f)||f.alpha===0)return 'exact';
 const v=Math.abs(f.omega),T=Math.min(v/f.alpha,f.steps*f.dt),s=v*T-.5*f.alpha*T*T;
 const gap=f.omega>0?f.hi-f.theta:f.omega<0?f.theta-f.lo:Infinity;
 return s>gap+angleTol(f)?'reject':'exact';
}
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
// Generate a boundary from independent zero-target update, not formula.
function bruteBraking(v,alpha,dt,steps){
 let x=0,w=v;for(let i=0;i<steps;i++){const h=alpha*dt;w+=Math.max(-h,Math.min(h,-w));x+=w*dt;}return x;
}
function makeFixture(f,view){
 const r=random((f.seed+Math.imul(view+1,96331))>>>0),sgn=(f.index+view)%2?1:-1,dt=[1/120,1/240,1/480][Math.floor(r()*3)],theta=(r()-.5)*1.6;
 let steps=24+Math.floor(r()*142),v=.35+4.2*r(),ratio=3+Math.floor(r()*87)+r(),alpha=v/(dt*ratio),target=0,targetKind='constant',flags={fixedClock:true,fixedHorizon:true,sameActualState:true,slewBoundKnown:true,semiImplicit:true,unwrapped:true,fixedInterval:true};
 let first=bruteBraking(v,alpha,dt,1),stop=bruteBraking(v,alpha,dt,steps),gap=stop+.04;
 if(view===0){gap=.35*first;} // unavoidable step 1
 if(view===1){gap=first+(stop-first)*.42;target=sgn*(v+1);} // future unavoidable
 if(view===2){gap=stop+(f.index%3===0?0:f.index%3===1?-1e-11:1e-11);} // uncertain edge
 if(view===3){gap=stop+.025+.04*r();} // feasible braking
 if(view===4){gap=stop+.015;target=sgn*(v+3.5);targetKind='brake-then-target';} // actual candidate can fail despite brake feasible
 if(view===5){steps=2+Math.floor(r()*2);const finite=bruteBraking(v,alpha,dt,steps),full=bruteBraking(v,alpha,dt,4096);gap=finite+(full-finite)*.35;} // horizon shorter than stop
 if(view===6){ratio=.15+.7*r();alpha=v/(dt*ratio);gap=.12*v*v/(2*alpha);} // full stop in one tick; continuous bound can falsely reject
 if(view===7){alpha=0;gap=.42*v*dt*steps;target=-sgn*v;} // no slew
 if(view===8){v=0;gap=.025;target=sgn*3;targetKind='constant';} // no outward initial rate
 if(view===9){gap=.2*first;flags.fixedClock=false;} // no usable certificate
 if(view===10){gap=-.01-.04*r();} // outside initial boundary
 if(view===11){ratio=4+Math.floor(r()*31)+(f.index%3===0?0:f.index%3===1?-1e-12:1e-12);alpha=v/(dt*ratio);
  stop=bruteBraking(v,alpha,dt,steps);gap=stop+.004;}
 if(view===12){gap=first+(stop-first)*.22;target=-sgn*(v+2);targetKind='alternating';} // varying rate targets
 const other=3+v*dt*steps;
 return {...flags,theta,omega:sgn*v,alpha,dt,steps,lo:sgn<0?theta-gap:theta-other,hi:sgn>0?theta+gap:theta+other,target,targetKind};
}
function evaluate({mode},fixture){
 if(![0,1,2].includes(mode)||!Number.isSafeInteger(fixture.seed)||!Number.isInteger(fixture.index))return {ok:false,loss:1e9};
 const rows=Array.from({length:13},(_,view)=>{
  const f=makeFixture(fixture,view),oracle=exact(f),trial=pipeline(f,mode),badContinuous=continuousComparison(f)==='reject'&&oracle.kind!=='reject';
  return {view,oracle:oracle.kind,trial:trial.kind,oracleSamples:oracle.samples,trialSamples:trial.samples,actualCalls:trial.actualCalls,cert:trial.cert,continuousFalseReject:Number(badContinuous),
   falseReject:Number(trial.kind==='reject'&&oracle.kind!=='reject'),falsePass:Number(trial.kind==='pass'&&oracle.kind!=='pass'),mismatch:Number(trial.kind!==oracle.kind)};
 });
 const sum=k=>rows.reduce((a,b)=>a+b[k],0),calls=sum('actualCalls');
 return {ok:sum('mismatch')===0,loss:calls/rows.length,views:rows.length,exactCalls:calls,savedCalls:rows.length-calls,exactSamples:sum('trialSamples'),referenceSamples:sum('oracleSamples'),
  falseReject:sum('falseReject'),falsePass:sum('falsePass'),mismatches:sum('mismatch'),continuousFalseReject:sum('continuousFalseReject'),rows};
}
module.exports={evaluate,exact,certify,pipeline,makeFixture,requiredExcursion,continuousComparison,bruteBraking};
