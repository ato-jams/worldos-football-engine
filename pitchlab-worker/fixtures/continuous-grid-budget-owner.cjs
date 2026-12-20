'use strict';
const clone=structuredClone,other=l=>l==='L'?'R':'L';
const rot=(v,a)=>{const c=Math.cos(a),s=Math.sin(a);return [c*v[0]-s*v[1],s*v[0]+c*v[1]]};
function initial(seed,leg){const d=((seed%23)-11)*.001;return {owner:{token:'goal-a',revision:3,eventId:'impact-7',leg,terminal:false},hip:[d,-d],reach:.92,maxAcceleration:350,minMargin:.008,budget:{candidate:0,shadow:0,mesh:0},contact:{ball:{p:[.27+d,.03-d],v:[.42,-.05]},shoes:{L:{p:[-.12+d,.13-d],v:[0,0]},R:{p:[-.12+d,-.13-d],v:[0,0]}},event:{id:'impact-7',impulse:[.18,.03],applied:true},flags:{hit:true,external:false}},support:{landing:null,targetVelocity:null,metrics:null,commits:0}};}
function target(index,seed){const a=index<8?index*Math.PI/4:.19+(seed%101)/101*5.61,s=.22+((seed>>>3)%12)*.21;return [Math.cos(a)*s,Math.sin(a)*s];}
const full={candidate:4,shadow:6,mesh:3},short={candidate:4,shadow:5,mesh:3};
function proposal(id,leg,v,over={}){return {id,ownerToken:'goal-a',revision:3,eventId:'impact-7',leg,targetVelocity:v,cost:clone(full),attack:'none',...over};}
function base(recipe){
 const leg=recipe.index%2?'L':'R',state=initial(recipe.seed,leg),v=target(recipe.index,recipe.seed),q=proposal(`p-${recipe.index}`,leg,v),frames=[];
 if(recipe.index<=9)frames.push({addBudget:clone(full),proposals:[recipe.index===9?{...q,attack:'ball'}:q]});
 else if(recipe.index===10)frames.push({addBudget:clone(short),proposals:[{...q,attack:'ball'}]});
 else if(recipe.index===11)frames.push({addBudget:clone(full),proposals:[{...q,ownerToken:'goal-b',attack:'ball'}]});
 else if(recipe.index===12)frames.push({addBudget:clone(full),proposals:[{...q,forceMargin:.004,attack:'other-shoe'}]});
 else if(recipe.index===13)frames.push({addBudget:clone(full),proposals:[{...q,attack:'owner-swap'}]});
 else if(recipe.index===14)frames.push({addBudget:{candidate:8,shadow:12,mesh:6},proposals:[q,clone(q)]});
 else frames.push({addBudget:clone(short),proposals:[clone(q)]},{addBudget:{candidate:0,shadow:1,mesh:0},proposals:[clone(q)]});
 return {state,frames};
}
const mapPoint=(v,view)=>view===2?[v[0],-v[1]]:view===3?rot(v,.71).map((x,i)=>x+[1.7,-.9][i]):v.slice();
const mapVector=(v,view)=>view===2?[v[0],-v[1]]:view===3?rot(v,.71):v.slice();
const mapLeg=(l,view)=>view===2?other(l):l;
function transform(data,view){
 const x=clone(data),s=x.state,old=clone(s.contact.shoes);s.hip=mapPoint(s.hip,view);s.contact.ball.p=mapPoint(s.contact.ball.p,view);s.contact.ball.v=mapVector(s.contact.ball.v,view);s.contact.event.impulse=mapVector(s.contact.event.impulse,view);
 for(const leg of ['L','R']){const target=mapLeg(leg,view);s.contact.shoes[target]={p:mapPoint(old[leg].p,view),v:mapVector(old[leg].v,view)};}s.owner.leg=mapLeg(s.owner.leg,view);
 for(const frame of x.frames){for(const q of frame.proposals){q.leg=mapLeg(q.leg,view);q.targetVelocity=mapVector(q.targetVelocity,view);}if(view===1)frame.proposals.reverse();}
 return x;
}
function materialize(recipe,view=0){if(!recipe||!['train','holdout'].includes(recipe.split)||!Number.isInteger(recipe.seed)||!Number.isInteger(recipe.index)||recipe.index<0||recipe.index>=16)return null;const x=transform(base(recipe),view);x.frames=x.frames.map((f,i)=>({...f,frame:i}));return {id:recipe.id,split:recipe.split,seed:recipe.seed,index:recipe.index,view,...x};}
const recipes=split=>Array.from({length:16},(_,index)=>({id:`${split}-${String(index+1).padStart(2,'0')}`,split,seed:(split==='train'?33191:73117)+index*7879,index}));
const baseline={continuous:0,preflight:0,owner:0,atomic:0,replay:0},candidates=[
 {continuous:1,preflight:0,owner:0,atomic:0,replay:0},
 {continuous:1,preflight:1,owner:0,atomic:0,replay:0},
 {continuous:1,preflight:1,owner:1,atomic:0,replay:0},
 {continuous:1,preflight:1,owner:1,atomic:1,replay:0},
 {continuous:1,preflight:1,owner:1,atomic:1,replay:1}
];
const task={id:'synthetic-continuous-grid-budget-owner-transaction',adapter:'adapters/continuous-grid-budget-owner.cjs',evidence:'Public artificial continuous target-velocity and fixed-eight special-case support transaction. It validates label-free continuous vector planning, exact per-kind finite-budget preflight, owner/revision/event/leg binding, physical guard separation, atomic owner-shoe-only commit and replay quarantine under mirror and rigid transforms. No game source, Sites/archive records, human measurements, technique labels, human feasibility or runtime adoption claim.',baseline,training:recipes('train'),holdout:recipes('holdout'),candidates,batchSize:5,matrixShards:5,minImprovement:.001,maxHoldoutRegression:0};
module.exports={task,materialize,transform,mapPoint,mapVector,mapLeg,target};

