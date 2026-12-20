'use strict';
const clone=structuredClone;
function recipes(seed,split){return Array.from({length:16},(_,index)=>({id:split+'-'+String(index+1).padStart(2,'0'),seed,split,index,maxViews:4}));}
function materialize(r){
 if(!r||!['train','holdout'].includes(r.split)||!Number.isInteger(r.seed)||!Number.isInteger(r.index)||r.index<0||r.index>=16||r.id!==r.split+'-'+String(r.index+1).padStart(2,'0'))return null;
 const q=((r.seed^Math.imul(r.index+1,2654435761))>>>0)/2**32,mass=.43,leg=r.index%2?'L':'R',before=[.1+q*.03,(q-.5)*.04],J=[.11+(q%.02),(q-.5)*.012],after=[before[0]+J[0]/mass,before[1]+J[1]/mass];
 const event={id:'impact-'+r.id,index:0,tick:7,t:.2+(q%.6),source:'internal',leg,planToken:'plan-'+r.id,mass,ballBefore:before,ballAfter:after,endBall:[after[0]+.04,after[1]],shoe:[-.1,.03],recoil:[-.06,.04],normal:[1,0],impulse:J};
 const raw={id:r.id,maxViews:r.maxViews,events:[event],actualEventId:event.id,actualEventIndex:0,consumedEventIds:[],plan:{token:event.planToken,expectedLeg:leg,consumed:false},expect:{recorded:true,impulseSuccess:true,planOwned:true}};
 switch(r.index){
  case 2:event.impulse=[0,0];event.ballAfter=clone(event.ballBefore);raw.expect={recorded:true,impulseSuccess:false,planOwned:false};break;
  case 3:event.source='external';raw.expect.planOwned=false;break;
  case 4:raw.plan.expectedLeg=leg==='L'?'R':'L';raw.expect.planOwned=false;break;
  case 5:raw.actualEventIndex=1;raw.expect={recorded:false,impulseSuccess:false,planOwned:false};break;
  case 6:raw.consumedEventIds=[event.id];raw.expect.planOwned=false;break;
  case 7:delete event.recoil;raw.expect={recorded:false,impulseSuccess:false,planOwned:false};break;
  case 8:raw.events.push({...clone(event),index:1});raw.expect={recorded:false,impulseSuccess:false,planOwned:false};break;
  case 9:event.t=1.01;raw.expect={recorded:false,impulseSuccess:false,planOwned:false};break;
  case 10:event.impulse=[Infinity,0];raw.expect={recorded:false,impulseSuccess:false,planOwned:false};break;
  case 11:event.normal=[.8,.8];raw.expect={recorded:false,impulseSuccess:false,planOwned:false};break;
  case 12:event.ballAfter=[event.ballAfter[0]+.01,event.ballAfter[1]];raw.expect={recorded:false,impulseSuccess:false,planOwned:false};break;
  case 13:{const decoy={...clone(event),id:'decoy-'+r.id,index:0};event.index=1;raw.events=[decoy,event];raw.actualEventIndex=1;break;}
  case 14:raw.plan.token='replacement';raw.expect.planOwned=false;break;
  case 15:event.endBall=[event.endBall[0]];raw.expect={recorded:false,impulseSuccess:false,planOwned:false};break;
 }
 return raw;
}
const task={id:'synthetic-immutable-touch-result-witness',adapter:'adapters/touch-result-witness.cjs',evidence:'Public artificial immutable TouchResult witness: exact actual-event ID/index, one-time plan ownership, subtick contact state, no delayed alias mutation, and fail-closed zero-impulse/external/other-leg/malformed cases. No game code, private material, human measurements, technique labels or physical-feasibility claim.',baseline:{copy:0,freeze:0,bind:0,strict:0},training:recipes(52691,'train'),holdout:recipes(88411,'holdout'),candidates:[{copy:1,freeze:0,bind:0,strict:0},{copy:1,freeze:1,bind:0,strict:0},{copy:1,freeze:1,bind:1,strict:0},{copy:1,freeze:1,bind:1,strict:1},{copy:1,freeze:0,bind:1,strict:1}],batchSize:5,matrixShards:5,minImprovement:.001,maxHoldoutRegression:0};
module.exports={task,materialize};
