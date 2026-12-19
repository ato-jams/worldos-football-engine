'use strict';
// Frozen artificial generator and independent seeds; no data download.
// Independent construction of transformed fixtures; not the adapter's parity helper.
function place(fixture,angle,shift,flip,reverse){
 const c=Math.cos(angle),s=Math.sin(angle);
 const vector=([x,y])=>[c*x-s*(flip?-y:y),s*x+c*(flip?-y:y)];
 const point=v=>vector(v).map((x,i)=>x+shift[i]);
 for(const f of fixture.frames){
  for(const e of f.events){
   for(const k of ['normal','ballBefore','ballAfter','footBefore','impulse'])e[k]=vector(e[k]);
   for(const k of ['ballPos','footPos'])e[k]=point(e[k]);
  }
  f.support.com=point(f.support.com);f.support.ballPos=point(f.support.ballPos);f.support.ballV=vector(f.support.ballV);
  for(const foot of f.support.feet){foot.pos=point(foot.pos);foot.shear=vector(foot.shear);foot.slip=vector(foot.slip);
   if(flip)foot.id=foot.id==='left'?'right':'left';}
  for(const o of f.options){o.pressure=point(o.pressure);o.foot=point(o.foot);o.velocity=vector(o.velocity);}
  if(reverse){f.events.reverse();f.options.reverse();f.support.feet.reverse();}
 }
 return fixture;
}
const clone=x=>structuredClone(x);
const rand=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
function makeFixture(seed,prefix,i){
 const u=rand((seed^Math.imul(i+1,0x9e3779b1))>>>0),between=(a,b)=>a+(b-a)*u();
  const mass=.43,footR=.10,ballR=.10,J=[between(.09,.14),between(-.015,.015)],m=between(60,80),mg=m*9.81;
  const event={id:'impact-1',tick:1,normal:[1,0],ballPos:[footR+ballR,0],footPos:[0,0],
   ballBefore:[.1,0],footBefore:[.65,.05],ballAfter:[.1+J[0]/mass,J[1]/mass],impulse:J,mass,footR,ballR,mu:.45};
  const support={complete:true,flatHeight:true,mass:m,mu:.6,patchR:.18,footR,ballR,
   ballPos:[between(.62,.79),between(-.08,.08)],ballV:[between(.2,.5),between(-.04,.04)],com:[.015,0],
   feet:[{id:'left',pos:[0,.11],N:.45*mg,z:0,vz:0,shear:[4,1],slip:[0,0]},
         {id:'right',pos:[0,-.11],N:.55*mg,z:0,vz:0,shear:[3,-1],slip:[0,0]}]};
  const goal={maxSpeed:between(.8,1.35),maxDuration:.48};
  const templateCount=3+Math.floor(u()*5),optionCount=6+Math.floor(u()*13);
  const classification=(i+(prefix==='holdout'?4:0))%9;
  const templates=Array.from({length:templateCount},(_,j)=>{
   let o={pressure:[between(-.06,.06),between(-.06,.06)],foot:[between(.03,.23),between(-.18,.18)],
    velocity:[between(.08,.55),between(-.15,.15)],error:.005,speedError:.015,duration:between(.14,.32)};
   if(classification===2||j%4===2)o.velocity=[goal.maxSpeed+.2,.0];
   if(classification===3||j%5===3)o.velocity=[goal.maxSpeed-.005,0];
   return o;
  });
  // A mix of identical numerical certificates with different stable candidate IDs,
  // independent inputs and deliberate boundary uncertainty.
  let options=Array.from({length:optionCount},(_,j)=>({id:'option-'+String(j).padStart(2,'0'),...clone(templates[j%templateCount])}));
  if(i%4===0)options=options.map((o,j)=>({...o,duration:o.duration+j*.001}));
  const initialEvents=i===5?[]:i===6?[{...event,impulse:[0,0]}]:i===7?[event,{...event,id:'distinct-simultaneous'}]:
   i===8?[event,{...event,ballBefore:[.2,0]}]:[event,clone(event)];
  const budget=2+Math.floor(u()*4),last=8+Math.floor(u()*4);
  const frames=[{tick:0,complete:i!==19,events:[],support:clone(support),goal:clone(goal),options:clone(options),revision:'r0',expiry:12,budget},
   {tick:1,complete:true,events:clone(initialEvents),support:clone(support),goal:clone(goal),options:clone(options),revision:'r0',expiry:12,budget}];
  for(let tick=2;tick<=last;tick++){
   const f={tick,complete:true,events:tick===2?[clone(event)]:[],support:clone(support),
    goal:clone(goal),options:clone(options),revision:'r0',expiry:i===13?6:12,budget};
   // Stale replay is never applied; remove it when initial evidence deliberately conflicts.
   if(i>=5&&i<=8)f.events=[];
   if(i===9)f.support.feet[0].N=-.1;
   if(i===10&&tick<5)f.support.complete=false;
   if(i===11&&tick<=4)f.support.ballPos=[.10,.11];
   if(i===12&&tick===5){f.revision='r1';f.goal.maxSpeed+=.25;}
   if(i===14){f.revision='r'+tick;f.support.com[0]+=.001*tick;}
   if(i===15&&tick===6){f.goal.maxDuration=.08;f.revision='r1';}
   if(i===16&&tick===6){f.options[0].velocity=[5,0];f.revision='r1';}
   if(i===17&&tick===6)f.complete=false;
   if(i===18&&tick===6)f.events=[{...event,id:'future-impact',tick:90}];
   frames.push(f);
  }
  const fixture={id:prefix+'-'+String(i+1).padStart(2,'0'),frames};
  return place(fixture,between(-2.4,2.4),[between(-3,3),between(-3,3)],i%2===0,i%3===0);
}
function recipes(seed,split){return Array.from({length:20},(_,index)=>({id:split+'-'+String(index+1).padStart(2,'0'),seed,split,index}));}
function materialize(r){
 if(!r||!Number.isInteger(r.seed)||r.seed<0||r.seed>0xffffffff||!Number.isInteger(r.index)||r.index<0||r.index>=20||!['train','holdout'].includes(r.split)||r.id!==r.split+'-'+String(r.index+1).padStart(2,'0'))return null;
 return makeFixture(r.seed,r.split,r.index);
}
const task={id:'synthetic-post-contact-admission-checkpoint',adapter:'adapters/post-contact-admission.cjs',
 evidence:'Artificial P08/P09/P10 evidence admission state machine. Ball translational impulse evidence, constant-height flat support and separation observation precede finite next-admission candidates. Distance/speed guard intervals give certification, explicit rejection or intrinsic uncertainty; finite budget gives a distinct unknown. Immutable snapshot checkpoint and bounded exact numeric memo only; no full physical movement, contact solver, biomechanical measurement or private game source.',
 baseline:{resume:0,cacheSlots:0},training:recipes(72013,'train'),holdout:recipes(98179,'holdout'),
 candidates:[{resume:1,cacheSlots:0},...([4,8,16].flatMap(cacheSlots=>[{resume:0,cacheSlots},{resume:1,cacheSlots}]))],
 batchSize:7,minImprovement:.001,maxHoldoutRegression:0};
module.exports={task,materialize};
