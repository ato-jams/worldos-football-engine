'use strict';
// Synthetic one-dimensional point trajectory, not a human joint/foot
// model. Endpoint position/velocity are equal in all candidates.
// Physical time T is fixed; acceleration matching varies at the join.
function evaluate(profile,f){
 const {T,p0,p1,v0,v1,a0,a1}=f, a=profile.match*a0;
 const c0=p0,c1=T*v0,c2=.5*T*T*a,
       P=p1-c0-c1-c2,V=T*v1-c1-2*c2,A=T*T*a1-2*c2;
 const c3=10*P-4*V+A/2,c4=-15*P+7*V-A,c5=6*P-3*V+A/2;
 const pos=u=>c0+c1*u+c2*u*u+c3*u**3+c4*u**4+c5*u**5;
 const vel=u=>(c1+2*c2*u+3*c3*u*u+4*c4*u**3+5*c5*u**4)/T;
 const acc=u=>(2*c2+6*c3*u+12*c4*u*u+20*c5*u**3)/T**2;
 // Exact integral of squared jerk over the fixed duration via polynomial.
 const j=[6*c3,24*c4,60*c5].map(x=>x/T**3);
 const jerkEnergy=T*j.reduce((s,x,i)=>s+j.reduce((q,y,k)=>q+x*y/(i+k+1),0),0);
 // Acceleration extrema: endpoints and roots of jerk.
 const u=[0,1],D=j[1]**2-4*j[2]*j[0];
 if(Math.abs(j[2])>1e-12&&D>=0){for(const z of [(-j[1]-Math.sqrt(D))/(2*j[2]),(-j[1]+Math.sqrt(D))/(2*j[2])])if(z>0&&z<1)u.push(z)}
 else if(Math.abs(j[1])>1e-12){const z=-j[0]/j[1];if(z>0&&z<1)u.push(z)}
 const peak=Math.max(...u.map(z=>Math.abs(acc(z)))),jump=Math.abs(acc(0)-a0);
 const endpoint=Math.max(Math.abs(pos(0)-p0),Math.abs(pos(1)-p1),Math.abs(vel(0)-v0),Math.abs(vel(1)-v1),Math.abs(acc(1)-a1));
 // Dimensionally acceleration: jerk RMS times T, plus junction jump.
 const jerkRms=Math.sqrt(Math.max(0,jerkEnergy/T)),loss=jump+T*jerkRms*.1;
 return {ok:T>0&&[peak,jump,jerkEnergy,loss,endpoint].every(Number.isFinite)&&endpoint<1e-7&&peak<=f.accBudget,loss,peak,jump,jerkRms,jerkEnergy,endpoint};
}
module.exports={evaluate};
