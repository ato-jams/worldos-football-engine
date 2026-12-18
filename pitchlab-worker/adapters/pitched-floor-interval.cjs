'use strict';
// Independently generated rigid segment, vertical translation and pitch linear in normalized time.
// No Site geometry or collected input is used. Units: m, rad.
const evalAt=(z,dz,t,dt,x,u)=>z+dz*u+x*Math.sin(t+dt*u);
function exact(f){
 const {z0,z1,a0,a1,endpoints}=f,dz=z1-z0,dt=a1-a0;
 return Math.min(...endpoints.flatMap(x=>{
  const times=[0,1],ratio=-dz/(x*dt);
  if(Number.isFinite(ratio)&&ratio>=-1&&ratio<=1){
   const a=Math.acos(ratio);
   for(const root of [a,-a]){const u=(root-a0)/dt;if(u>0&&u<1)times.push(u)}
  }
  return times.map(u=>evalAt(z0,dz,a0,dt,x,u));
 }));
}
function evaluate({mode,segments},f){
 const {z0,z1,a0,a1,endpoints,margin}=f,dz=z1-z0,dt=a1-a0;
 if(![0,1,2].includes(mode)||!Number.isInteger(segments)||segments<1||segments>128||
  ![z0,z1,a0,a1,margin,...endpoints].every(Number.isFinite)||Math.max(Math.abs(a0),Math.abs(a1))>Math.PI/2||margin<0)
  throw new RangeError('fixture');
 let lower=Infinity,calls=0;
 for(let j=0;j<segments;j++)for(const x of endpoints){
  const u=j/segments,v=(j+1)/segments,a=a0+dt*u,b=a0+dt*v;
  const p=evalAt(z0,dz,a0,dt,x,u),q=evalAt(z0,dz,a0,dt,x,v);
  calls++;
  let bound=Math.min(z0+dz*u,z0+dz*v)+Math.min(x*Math.sin(a),x*Math.sin(b));
  if(mode>0){
   const curvature=Math.max(0,-x*dt*dt*Math.sin(a),-x*dt*dt*Math.sin(b));
   bound=Math.max(bound,Math.min(p,q)-curvature*(v-u)**2/8);
  }
  if(mode===2){
   const cosMin=Math.min(Math.cos(a),Math.cos(b)),cosMax=a*b<=0?1:Math.max(Math.cos(a),Math.cos(b));
   const d0=dz+x*dt*cosMin,d1=dz+x*dt*cosMax;
   if(Math.min(d0,d1)>=0)bound=Math.max(bound,p);
   if(Math.max(d0,d1)<=0)bound=Math.max(bound,q);
  }
  lower=Math.min(lower,bound);
 }
 const target=exact(f),accepted=lower>=margin;
 return {ok:lower<=target+1e-12&&(!accepted||target>=margin-1e-12),loss:Math.max(0,target-lower)+Number(!accepted&&target>=margin)+calls/100000,lower,target,accepted,calls};
}
module.exports={exact,evaluate};
