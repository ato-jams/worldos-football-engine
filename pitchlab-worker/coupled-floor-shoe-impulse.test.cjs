'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),A=require('./adapters/coupled-floor-shoe-impulse.cjs');
const clone=structuredClone,err=(a,b)=>Math.hypot(...a.map((x,i)=>x-b[i])),near=(a,b)=>assert(Math.abs(a-b)<1e-9,`${a} != ${b}`);
const base=()=>({m:.43,M:3,R:.11,I:.43*.11**2*.4,e:.25,muS:0,muG:0,angle:0,pre:[0,0,0,1,0],floorAtContact:true,shoeAtContact:true,onlyTwoContacts:true,fixedStationaryFloor:true,translationalShoeOnly:true});
function usable(f){const x=A.propose(f,1).proposal;assert(A.admission(f,x).ok);return x;}
test('independent analytic frictionless horizontal and inclined normal restitution',()=>{
 const f=base(),N=(1+f.e)/(1/f.m+1/f.M),p=usable(f);near(p.j[0],N);near(p.j[1],0);near(p.j[2],0);near(p.j[3],0);near(p.post[0],N/f.m);near(p.post[3],1-N/f.M);
 const q=base();q.angle=-.47;q.pre[3]=Math.cos(q.angle);q.pre[4]=Math.sin(q.angle);
 const c=Math.cos(q.angle),s=Math.sin(q.angle),n=(1+q.e)/(1/q.M+c*c/q.m),o=usable(q);
 near(o.j[0],n);near(o.j[2],-s*n);near(o.post[1],0);near(o.post[0],c*n/q.m);
});
test('pivoted 4x4 and independent normal elimination agree, all contact modes, no mutation',()=>{
 let active=0,tangent=0,stick=0,open=0;
 for(const family of [0,1])for(const f of A.fixtures({family,seed:family?22425:6513,count:300})){
  const original=JSON.stringify(f),o=A.oracle(f),p=A.propose(f,1);
  assert.equal(p.distinct,o.solutions.length);assert.equal(JSON.stringify(f),original);if(o.solutions.length!==1){assert(!A.admission(f,p.proposal,o).ok);continue}
  const x=A.admission(f,p.proposal,o);assert(x.ok,JSON.stringify(x));
  assert(err(p.proposal.j,o.solutions[0].j)<1e-9);assert(err(p.proposal.post,o.solutions[0].post)<1e-9);
  assert(x.ball<1e-9&&x.shoe<1e-9&&x.angular<1e-9&&x.momentum<1e-9&&x.workErr<1e-9&&x.energyGain<1e-9);
  if(x.floorImpulse>1e-8){active++;if(Math.abs(p.proposal.post[0]+f.R*p.proposal.post[2])<=1e-8)stick++;}else open++;
  if(x.floorTangent>1e-8)tangent++;
 }
 assert(active>30&&open>30&&tangent>30&&stick>5);
});
test('mirror across vertical plane flips angular/tangent signs; floor-relative translation is not a Galilean boost',()=>{
 const f={...base(),angle:-.35,muS:.55,muG:.6,pre:[.8,0,5,1.8,-.5]},p=usable(f),
 q={...f,angle:Math.PI-f.angle,pre:f.pre.map((x,i)=>[0,2,3].includes(i)?-x:x)},o=usable(q);
 assert(err(o.j,[p.j[0],-p.j[1],p.j[2],-p.j[3]])<1e-9);
 assert(err(o.post,p.post.map((x,i)=>[0,2,3].includes(i)?-x:x))<1e-9);
 const b=clone(f);b.pre[0]-=4;b.pre[3]-=4;const v=usable(b);assert(err(v.j,p.j)>1e-4);
});
test('malformed, unsupported, closure, restitution, Coulomb and energy tamper guards',()=>{
 const f={...base(),angle:-.35,muS:.55,muG:.6,pre:[.8,0,5,1.8,-.5]},p=usable(f);
 for(const m of [q=>q.floorAtContact=false,q=>q.shoeAtContact=false,q=>q.fixedStationaryFloor=false,q=>q.onlyTwoContacts=false,q=>q.translationalShoeOnly=false,q=>q.pre[1]=-.1,q=>q.angle=Math.PI/2,q=>q.I=NaN,q=>q.pre=null,q=>q.pre[3]=-2,q=>q.m=0]){
  const q=clone(f);m(q);assert(!A.scope(q));assert(!A.admission(q,p).ok);
 }
 const changes=[x=>x.j[0]+=.02,x=>x.j[1]+=.02,x=>x.j[2]+=.02,x=>x.j[3]+=.02,x=>x.j[2]=-.001,x=>x.post[0]+=.02,x=>x.post[1]=-.02,x=>x.post[2]+=.02,x=>x.post[3]+=.02,x=>x.post[4]+=.02,x=>x.post[1]=NaN,x=>x.pre={},x=>x.pre=[0,0,0,0,0],x=>x.post=[]];
 for(const m of changes){const x=clone(p);m(x);assert(!A.admission(f,x).ok);}
});
test('same scope: floor friction omitted baseline withheld versus fully coupled solve',()=>{
 const spec={seed:1158825,count:200,family:1},b=A.evaluate({mode:0},spec),c=A.evaluate({mode:1},spec);
 assert(b.ok&&c.ok);assert.equal(b.opportunities,c.opportunities);assert.equal(b.unknown,c.unknown);assert(c.loss===0&&b.loss>.1);
 assert.equal(c.accepted,c.opportunities);assert.equal(c.invalidAdmitted,0);assert.equal(c.cardinalityMismatch,0);
 assert.equal(c.tangentFloor,b.withheld);assert(c.branches===b.branches);
});
