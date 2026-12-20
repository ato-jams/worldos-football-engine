'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),A=require('./adapters/anchored-query-bound.cjs');
const seed=(index,family)=>({seed:(42767+Math.imul(index+family*333,91283))>>>0,index,family});
test('exact legacy null/non-null and full local tuple: separate seeds, poses, scales and edges',()=>{
 let k=0;for(let family=0;family<2;family++)for(let i=0;i<160;i++){const f=A.fixtures(seed(i,family));for(const q of f){const x=A.local(q);for(let mode=1;mode<=3;mode++){if(A.rejects(q,mode))assert.equal(x,null);assert.deepEqual(A.query(q,mode,A.work()),x);}k++;}}
 assert.equal(k,20480);
});
test('mathematical bound from independently constructed accepted-box corners across yaw, pitch and pivot',()=>{
 const q0={anchor:[0,0,0],yaw:0,pitch:0,scale:1.6,radius:.17,padding:.02,lo:[-.13,-.11,-.035],hi:[.27,.16,.14],pivots:[-.11,.23],free:false,ball:[0,0,0]};
 for(const yaw of [-999,-3,0,3,999])for(const pitch of [-4,-Math.PI,-1.2,-.000001,0,.000001,1.2,Math.PI,4])for(const free of [false,true]){
  const q={...q0,yaw,pitch,free},ch=Math.cos(yaw),sh=Math.sin(yaw),c=Math.cos(pitch),s=Math.sin(pitch),p=free?0:s>=0?q.pivots[0]:q.pivots[1],e=q.radius/q.scale+q.padding;
  for(let k=0;k<8;k++){
   const [x,y,z]=q.lo.map((v,i)=>((k>>i&1)?q.hi[i]+e:v-e)*q.scale);
   const u=p+c*(x-p)-s*z,v=y,w=s*(x-p)+c*z;const b=[u*ch-v*sh,u*sh+v*ch,w];q.ball=b;
   for(let mode=1;mode<=3;mode++){const a=A.sphere(q,mode);assert(Math.hypot(...b)<=Math.sqrt(a.r2)+a.b+1e-10);assert(!A.rejects(q,mode));}
  }
 }
});
test('unsupported heading, scale, world magnitude, invalid pivot, negative expansion never fast-reject',()=>{
 const q=A.fixtures(seed(0,0))[50];
 for(const bad of [{yaw:1e12},{yaw:NaN},{anchor:[999999,0,0]},{pitch:Infinity},{scale:0},{radius:-.1},{padding:NaN},{pivots:[1000,2000]},{free:undefined}]){
  for(let mode=1;mode<=3;mode++)assert(!A.rejects({...q,...bad},mode));
 }
});
test('strict equality: no clipping on broad-bound boundary and exact near/far fallback',()=>{
 const q={anchor:[0,0,0],yaw:0,pitch:0,scale:1,radius:0,padding:0,lo:[-.1,-.1,-.1],hi:[.1,.1,.1],pivots:[-.07,.12],free:true,ball:[.1,.1,.1]}; // side via cos(pi/2) may be nonzero
 for(const p of [[.1,.1,.1],[.09999,.09999,.09999],[.11,.11,.11],[10,0,0]]){
  q.ball=p;for(let m=1;m<=3;m++)assert.deepEqual(A.query(q,m,A.work()),A.local(q));
 }
});
test('all registered modes show useful skip count, no accepted-query loss',()=>{
 for(let family=0;family<2;family++)for(let i=0;i<30;i++)for(let mode=1;mode<=3;mode++){let r=A.evaluate({mode},seed(i,family));assert(r.ok);assert.equal(r.falseReject,0);assert.equal(r.falseKeep,0);assert(r.loss<.95);}
});
