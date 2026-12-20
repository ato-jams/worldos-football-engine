'use strict';
// Public ball solver + a synthetic finite-mass translating contact patch.
// No human motion, support reaction, foot geometry, material rotation, or private source.
const B=require('../ball-core.cjs');
const add=(a,b)=>a.map((v,i)=>v+b[i]), sub=(a,b)=>a.map((v,i)=>v-b[i]);
const scale=(a,x)=>a.map(v=>v*x), dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
const mag=a=>Math.hypot(...a), unit=a=>scale(a,1/mag(a));
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const epsilon=1e-9;
function rng(seed){let s=seed>>>0;return()=>((s=Math.imul(s,1664525)+1013904223>>>0)/4294967296);}
function setup(f){
 const r=rng(f.seed), signed=x=>(2*r()-1)*x;
 if(f.regime!=='free3d'&&f.regime!=='frictionless-ground')return null;
 const ground=f.regime==='frictionless-ground',c=B.config({rho:0,g:ground?9.81:0,muGround:0,muRoll:0,muTwist:0,dt:f.dt});
 const n=unit([Math.cos(f.az),Math.sin(f.az),ground?0:signed(1)]);
 const ball=B.state([signed(3),signed(3),ground?c.r:2.3],[signed(2),signed(2),ground?0:signed(2)],ground?[0,0,signed(20)]:[signed(20),signed(20),signed(20)]);
 const mass=f.mass,e=f.e,mu=f.mu,tau=f.fraction*c.dt,h=c.dt-tau;
 const offset=scale(n,-c.r), materialBall=add(ball.v,cross(ball.w,offset));
 // A relative closing velocity, with independently varying tangential slip.
 const raw=[signed(2),signed(2),ground?0:signed(2)], tang=sub(raw,scale(n,dot(raw,n)));
 const bodyV=add(add(materialBall,tang),scale(n,f.closing));
 const impactCentre=add(ball.p,scale(ball.v,tau)), impactPatch=add(impactCentre,offset);
 const startPatch=sub(impactPatch,scale(bodyV,tau));
 // Known TOI in a free, fixed-normal patch model; no collision discovery claim.
 return {c,n,ball,mass,e,mu,tau,h,offset,bodyV,startPatch,impactPatch,impactCentre,ground};
}
// Independent closed-form reference. No use of strike or step here.
function reference(x){
 const {ball,c,mass,e,mu,n,offset,bodyV,tau,h,impactPatch,impactCentre}=x;
 // Effective scalar mobility for distinct normal and tangential axes.
 const vRel=sub(add(ball.v,cross(ball.w,offset)),bodyV),vn=dot(vRel,n);
 const vt=sub(vRel,scale(n,vn)),d=mag(vt),A=1/c.m+1/mass;
 const jn=vn<0?-(1+e)*vn/A:0,jt=Math.min(mu*jn,d/(A+c.r*c.r/c.I));
 const J=add(scale(n,jn),d===0?[0,0,0]:scale(vt,-jt/d));
 const outV=add(ball.v,scale(J,1/c.m)),outW=add(ball.w,scale(cross(offset,J),1/c.I));
 const postV=sub(bodyV,scale(J,1/mass));
 return {J,outV,outW,postV,vn,jn,jt,ballEnd:add(impactCentre,scale(outV,h)),patchEnd:add(impactPatch,scale(postV,h)),
  eventCount:vn<0?1:0,relativeNormal:dot(sub(outV,postV),n),t:tau+h};
}
function evaluate(profile,f){
 if(profile.mode!==0&&profile.mode!==1)throw Error('invalid mode');
 const x=setup(f);
 if(!x)return {ok:true,loss:0,scope:'unknown',pathPass:null,expectedPathPass:null,falseAccept:0,falseReject:0,lostFeasibleReference:0,ballSteps:0,strikes:0,pathEvaluations:0};
 const {c,n,ball,mass,e,mu,tau,h,offset,bodyV,startPatch,impactPatch}=x;
 const ref=reference(x);
 // Preserve all prior states. Propagate to the same TOI, strike once, then continue.
 const at=tau>0?B.step(ball,c,tau):ball;
 const hit=B.strike(at,{normal:n,velocity:bodyV,mass,e,mu},c);
 const end=h>0?B.step(hit.ball,c,h):hit.ball;
 // Baseline used the precommitted translational endpoint even after the recoil.
 // Candidate integrates the returned equal-and-opposite velocity for the unelapsed remainder only.
 const actualPatch=add(startPatch,scale(bodyV,tau));
 const remainderV=profile.mode===1?hit.bodyVelocity:bodyV;
 const endpoint=add(actualPatch,scale(remainderV,h));
 const commonImpulseError=mag(sub(hit.J,ref.J));
 const ballEndError=mag(sub(end.p,ref.ballEnd));
 const bodyVelocityError=mag(sub(hit.bodyVelocity,ref.postV));
 const vError=mag(sub(end.v,ref.outV)),wError=mag(sub(end.w,ref.outW));
 const momentumError=mag(sub(add(scale(hit.ball.v,c.m),scale(hit.bodyVelocity,mass)),add(scale(at.v,c.m),scale(bodyV,mass))));
 // Global angular momentum: include orbital angular momentum of both masses about the origin.
 const angular=(bp,bv,bw,fp,fv)=>add(add(cross(bp,scale(bv,c.m)),scale(bw,c.I)),cross(fp,scale(fv,mass)));
 const angularError=mag(sub(angular(at.p,hit.ball.v,hit.ball.w,actualPatch,hit.bodyVelocity),angular(at.p,at.v,at.w,actualPatch,bodyV)));
 const energy=(v,w,b)=>.5*(c.m*dot(v,v)+c.I*dot(w,w)+mass*dot(b,b));
 const energyGain=energy(hit.ball.v,hit.ball.w,hit.bodyVelocity)-energy(at.v,at.w,bodyV);
 const Jn=dot(hit.J,n),Jt=mag(sub(hit.J,scale(n,Jn)));
 const frictionExceeded=Math.max(0,Jt-mu*Jn);
 const normalError=Math.abs(dot(sub(hit.ball.v,hit.bodyVelocity),n)-ref.relativeNormal);
 const clockError=Math.abs(end.t-ref.t);
 const contactError=Math.abs(mag(sub(at.p,actualPatch))-c.r);
 const preGap=dot(sub(ball.p,startPatch),n)-c.r;
 const eventCount=end.events.filter(e=>e.type==='body').length;
 const validEvents=end.events.length===ref.eventCount&&eventCount===ref.eventCount&&(!eventCount||Math.abs(end.events[0].t-tau)<epsilon);
 const commonOk=[commonImpulseError,ballEndError,bodyVelocityError,vError,wError,momentumError,angularError,frictionExceeded,normalError,clockError,contactError].every(z=>Number.isFinite(z)&&z<=epsilon)&&energyGain<=epsilon&&Jn>=-epsilon&&preGap>=-epsilon&&validEvents;
 // Signed separation of a local fixed-normal tangent patch; validation at 17 times, not full mesh CCD.
 let minimumGap=Infinity,maxEndpointError=0,minReferenceGap=Infinity,pathEvaluations=0;
 for(let i=0;i<=16;i++){
  const dt=h*i/16, bp=add(at.p,scale(hit.ball.v,dt)),fp=add(actualPatch,scale(remainderV,dt));
  const rp=add(impactPatch,scale(ref.postV,dt));
  minimumGap=Math.min(minimumGap,dot(sub(bp,fp),n)-c.r);
  minReferenceGap=Math.min(minReferenceGap,dot(sub(add(x.impactCentre,scale(ref.outV,dt)),rp),n)-c.r);
  maxEndpointError=Math.max(maxEndpointError,mag(sub(fp,rp)));pathEvaluations++;
 }
 const endpointError=mag(sub(endpoint,ref.patchEnd));
 // Independent classifier for this profile: in this model gap and error are linear in elapsed time.
 const expectedRemainderV=profile.mode===1?ref.postV:bodyV;
 const expectedMinimumGap=Math.min(0,h*dot(sub(ref.outV,expectedRemainderV),n));
 const expectedMaxPathError=h*mag(sub(expectedRemainderV,ref.postV));
 const expectedPathPass=expectedMinimumGap>=-epsilon&&expectedMaxPathError<=epsilon;
 const referenceFeasible=minReferenceGap>=-epsilon;
 const pathPass=minimumGap>=-epsilon&&maxEndpointError<=epsilon;
 // Baseline must be a numerically valid comparison row for worker contract. It is NOT a path pass.
 // Endpoint discrepancy is scored independently of penetration: e.g. high restitution can have clearance but wrong recoil.
 const loss=(maxEndpointError+Math.max(0,-minimumGap))*1000;
 return {ok:commonOk,loss,scope:'supported-synthetic',pathPass,expectedPathPass,falseAccept:Number(pathPass&&!expectedPathPass),falseReject:Number(!pathPass&&expectedPathPass),lostFeasibleReference:Number(referenceFeasible&&!pathPass),expectedMinimumGap,expectedMaxPathError,minimumGap,minReferenceGap,endpointError,maxEndpointError,commonImpulseError,ballEndError,bodyVelocityError,vError,wError,momentumError,angularError,energyGain,frictionExceeded,normalError,clockError,contactError,preGap,eventCount,validEvents,ballSteps:Number(tau>0)+Number(h>0),strikes:1,pathEvaluations};
}
module.exports={evaluate,setup,reference};
