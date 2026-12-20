'use strict';

const KINDS=Object.freeze(['body-step','ball-step','strike-solve','mesh-sample','pose-sample','candidate-build','sort-items','shadow-tick']);
const clone=structuredClone;
const empty=()=>Object.fromEntries(KINDS.map(k=>[k,0]));
const req=(token,costs,behavior='admit',options={})=>({token,costs,behavior,...options});

function baseCase(index,seed){
 const n=1+(seed%3),b=empty(),add=(kind,amount)=>{b[kind]+=amount;};
 let frames=[];
 switch(index){
  case 0:add('body-step',n);frames=[{add:b,requests:[req('exact',{'body-step':n})]}];break;
  case 1:add('body-step',n-1);frames=[{add:b,requests:[req('short',{'body-step':n})]}];break;
  case 2:add('body-step',n);add('mesh-sample',n-1);frames=[{add:b,requests:[req('multi',{'body-step':n,'mesh-sample':n})]}];break;
  case 3:add('strike-solve',n);frames=[{add:b,requests:[req('physical',{'strike-solve':n},'reject',{witness:{guard:'normal-impulse',margin:-0.02,finite:true}})]}];break;
  case 4:add('strike-solve',n);frames=[{add:b,requests:[req('malformed-reject',{'strike-solve':n},'reject',{witness:{guard:'',margin:NaN,finite:false}})]}];break;
  case 5:add('pose-sample',n);frames=[{add:b,requests:[req('throws',{'pose-sample':n},'throw')]}];break;
  case 6:add('candidate-build',n);frames=[{add:b,requests:[req('early',{'candidate-build':n},'early')]}];break;
  case 7:add('ball-step',2*n);{const q=req('replay',{'ball-step':n});frames=[{add:b,requests:[q,clone(q)]}];}break;
  case 8:{const first=empty(),second=empty();first['shadow-tick']=n-1;second['shadow-tick']=1;const q=req('retry',{'shadow-tick':n});frames=[{add:first,requests:[clone(q)]},{add:second,requests:[clone(q)]}];break;}
  case 9:add('body-step',n);add('mesh-sample',n);frames=[{add:b,requests:[req('parent',{'body-step':n},'nested',{children:[req('child',{'mesh-sample':n})]})]}];break;
  case 10:add('body-step',n);add('pose-sample',n);frames=[{add:b,requests:[req('parent-throw',{'body-step':n},'nested-throw',{children:[req('child-kept',{'pose-sample':n})]})]}];break;
  case 11:add('body-step',n);add('mesh-sample',n-1);frames=[{add:b,requests:[req('parent-propagate',{'body-step':n},'nested-propagate',{children:[req('child-short',{'mesh-sample':n})]})]}];break;
  case 12:add('body-step',n);frames=[{add:b,requests:[req('invalid-cost',{'body-step':NaN})]}];break;
  case 13:add('candidate-build',n);frames=[{add:b,requests:[req('mutate',{'candidate-build':n},'mutate')]}];break;
  case 14:add('body-step',n);add('ball-step',n);frames=[{add:b,requests:[req('reentrant',{'body-step':n},'nested',{children:[req('reentrant',{'ball-step':n})]})]}];break;
  default:frames=[{add:b,requests:[{token:'missing-costs',behavior:'admit'}]}];
 }
 return frames;
}

function transformToken(token,view){
 if(view===2)return token+'-side';
 if(view===3)return token+'-rigid';
 if(view===4)return token+'-repeat';
 return token;
}
function transformRequest(q,view){
 const out=clone(q);out.token=transformToken(out.token,view);
 if(Array.isArray(out.children))out.children=out.children.map(x=>transformRequest(x,view));
 return out;
}
function materialize(recipe,view=0){
 if(!recipe||!['train','holdout'].includes(recipe.split)||!Number.isInteger(recipe.seed)||!Number.isInteger(recipe.index)||recipe.index<0||recipe.index>=16)return null;
 let frames=baseCase(recipe.index,recipe.seed);
 frames=frames.map((f,frame)=>({frame,add:clone(f.add),requests:f.requests.map(q=>transformRequest(q,view))}));
 if(view===1)for(const f of frames)f.requests.reverse();
 if(recipe.split==='holdout'&&recipe.index!==15){
  const gate=req(transformToken('holdout-gate-'+(recipe.seed%31),view),{},'admit');
  frames[0].requests.unshift(gate);
 }
 return {id:recipe.id,split:recipe.split,seed:recipe.seed,index:recipe.index,view,frames};
}

const recipes=split=>Array.from({length:16},(_,index)=>({id:`${split}-${String(index+1).padStart(2,'0')}`,split,seed:(split==='train'?71821:96317)+index*7919,index}));
const baseline={validate:0,atomic:0,precharge:0,sticky:0,typed:0};
const candidates=[
 {validate:1,atomic:0,precharge:0,sticky:0,typed:0},
 {validate:1,atomic:1,precharge:0,sticky:0,typed:0},
 {validate:1,atomic:1,precharge:1,sticky:0,typed:0},
 {validate:1,atomic:1,precharge:1,sticky:1,typed:0},
 {validate:1,atomic:1,precharge:1,sticky:1,typed:1}
];
const task={
 id:'synthetic-atomic-work-admission-executor',adapter:'adapters/atomic-work-admission.cjs',
 evidence:'Public artificial atomic executor for exact per-kind finite work admission. It verifies all-or-none preflight and debit, callback-after-debit, non-refundable executed work, typed admitted/rejected-physical/unknown-budget/unknown-capability outcomes, operation-token replay rules and nested shared-ledger behavior. No game source, Sites/archive records, human measurements, technique labels, physical feasibility or runtime adoption claim.',
 baseline,training:recipes('train'),holdout:recipes('holdout'),candidates,batchSize:5,matrixShards:5,minImprovement:.001,maxHoldoutRegression:0
};

module.exports={KINDS,task,materialize,empty};
