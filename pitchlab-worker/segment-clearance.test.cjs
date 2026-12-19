'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate,certify}=require('./adapters/segment-clearance.cjs');
test('analytic rotating-point and linear clearance, diverse synthetic sweeps',()=>{
 for(let i=0;i<80;i++){
  const f={kind:i%2?'line':'arc',start:[-1,.12+i*.007],delta:[2,-.09],obstacle:[.05,.02],r:1,angle:-1.1,turn:2.5,radius:.13+i*.005,margin:.005};
  for(const profile of [{},{endpoints:true},{adaptive:true}]){
   const q=evaluate(profile,f);assert(q.ok,JSON.stringify({i,profile,q}));assert.deepEqual(certify(profile,f),certify(profile,f));
  }
 }
});
