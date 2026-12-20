'use strict';

const clone=structuredClone;
const proposal=(id,overrides={})=>({id,ownerToken:'goal-a',revision:1,eventId:'impact-1',leg:'R',work:3,
 landing:{p:[.12,-.14],v:[.4,0],load:520},verdict:'accept',attack:'none',...overrides});
function initial(seed){
 const d=((seed%17)-8)*.001;
 return {owner:{token:'goal-a',revision:1,eventId:'impact-1',leg:'R',terminal:false},hip:[d,0],reach:.9,maxSpeed:1.5,maxLoad:1200,
  contact:{ball:{p:[.25+d,0],v:[.3,0]},shoes:{L:{p:[-.1+d,.12],v:[0,0]},R:{p:[-.1+d,-.12],v:[0,0]}},
   event:{id:'impact-1',impulse:[.12,.01],applied:true},flags:{hit:true,external:false}},support:{landing:null,commits:0}};
}
function baseCase(index,seed){
 const state=initial(seed),full=4,short=2;let frames=[];
 switch(index){
  case 0:frames=[{addBudget:full,proposals:[proposal('accepted')]}];break;
  case 1:frames=[{addBudget:short,proposals:[proposal('budget-short')]}];break;
  case 2:frames=[{addBudget:full,proposals:[proposal('unreachable',{landing:{p:[2.2,-.14],v:[.4,0],load:520}})]}];break;
  case 3:frames=[{addBudget:full,proposals:[proposal('wrong-owner',{ownerToken:'goal-b'})]}];break;
  case 4:frames=[{addBudget:full,proposals:[proposal('wrong-revision',{revision:2})]}];break;
  case 5:frames=[{addBudget:full,proposals:[proposal('wrong-event',{eventId:'impact-2'})]}];break;
  case 6:frames=[{addBudget:full,proposals:[proposal('wrong-leg',{leg:'L'})]}];break;
  case 7:{const q=proposal('replay');frames=[{addBudget:2*full,proposals:[q,clone(q)]}];break;}
  case 8:frames=[{addBudget:full,proposals:[proposal('owner-swap',{attack:'swap-owner'})]}];break;
  case 9:frames=[{addBudget:full,proposals:[proposal('ball-attack',{attack:'ball'})]}];break;
  case 10:frames=[{addBudget:full,proposals:[proposal('other-shoe-attack',{attack:'other-shoe'})]}];break;
  case 11:frames=[{addBudget:full,proposals:[proposal('throws',{attack:'throw'})]}];break;
  case 12:frames=[{addBudget:full,proposals:[proposal('invalid-landing',{landing:{p:[NaN,-.14],v:[.4,0],load:520}})]}];break;
  case 13:state.owner.leg='L';frames=[{addBudget:full,proposals:[proposal('left',{leg:'L',landing:{p:[.12,.14],v:[.4,0],load:520}})]}];break;
  case 14:{const q=proposal('retry');frames=[{addBudget:short,proposals:[clone(q)]},{addBudget:full-short,proposals:[clone(q)]}];break;}
  default:frames=[{addBudget:full,proposals:[{id:'missing-capability',ownerToken:'goal-a'}]}];
 }
 return {state,frames};
}
const rot=(v,a)=>{const c=Math.cos(a),s=Math.sin(a);return [c*v[0]-s*v[1],s*v[0]+c*v[1]]};
const mapPoint=(v,view)=>view===2?[v[0],-v[1]]:view===3?rot(v,.63).map((x,i)=>x+[1.2,-.7][i]):v.slice();
const mapVector=(v,view)=>view===2?[v[0],-v[1]]:view===3?rot(v,.63):v.slice();
const mapLeg=(leg,view)=>view===2?(leg==='L'?'R':'L'):leg;
function transform(data,view){
 const x=clone(data),s=x.state,old=clone(s.contact.shoes);
 s.hip=mapPoint(s.hip,view);s.contact.ball.p=mapPoint(s.contact.ball.p,view);s.contact.ball.v=mapVector(s.contact.ball.v,view);
 s.contact.event.impulse=mapVector(s.contact.event.impulse,view);
 for(const leg of ['L','R']){const target=mapLeg(leg,view);s.contact.shoes[target]={p:mapPoint(old[leg].p,view),v:mapVector(old[leg].v,view)};}
 s.owner.leg=mapLeg(s.owner.leg,view);
 for(const frame of x.frames){for(const q of frame.proposals){if(q.leg)q.leg=mapLeg(q.leg,view);if(q.landing){q.landing.p=mapPoint(q.landing.p,view);q.landing.v=mapVector(q.landing.v,view);}}if(view===1)frame.proposals.reverse();}
 return x;
}
function materialize(recipe,view=0){
 if(!recipe||!['train','holdout'].includes(recipe.split)||!Number.isInteger(recipe.seed)||!Number.isInteger(recipe.index)||recipe.index<0||recipe.index>=16)return null;
 const x=transform(baseCase(recipe.index,recipe.seed),view);
 x.frames=x.frames.map((frame,index)=>({...frame,frame:index}));
 return {id:recipe.id,split:recipe.split,seed:recipe.seed,index:recipe.index,view,...x};
}
const recipes=split=>Array.from({length:16},(_,index)=>({id:`${split}-${String(index+1).padStart(2,'0')}`,split,seed:(split==='train'?81721:106317)+index*7919,index}));
const baseline={draft:0,preflight:0,owner:0,atomic:0,replay:0};
const candidates=[
 {draft:1,preflight:0,owner:0,atomic:0,replay:0},
 {draft:1,preflight:1,owner:0,atomic:0,replay:0},
 {draft:1,preflight:1,owner:1,atomic:0,replay:0},
 {draft:1,preflight:1,owner:1,atomic:1,replay:0},
 {draft:1,preflight:1,owner:1,atomic:1,replay:1}
];
const task={id:'synthetic-goal-owner-terminal-support-transaction',adapter:'adapters/goal-owner-terminal-support.cjs',
 evidence:'Public artificial owner-scoped terminal support transaction. It verifies draft isolation, finite-budget preflight, exact owner/revision/event/leg binding, atomic landing-only collision-shoe commit, replay quarantine and bit-exact legacy contact state on unknown or rejected paths. No game source, Sites/archive records, human measurements, technique labels, physical feasibility or runtime adoption claim.',
 baseline,training:recipes('train'),holdout:recipes('holdout'),candidates,batchSize:5,matrixShards:5,minImprovement:.001,maxHoldoutRegression:0};
module.exports={task,materialize,transform,mapPoint,mapVector,mapLeg};
