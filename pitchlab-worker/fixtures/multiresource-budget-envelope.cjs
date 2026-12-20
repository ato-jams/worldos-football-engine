'use strict';

const WORK_UNITS=Object.freeze({
 'body-step':'integration','ball-step':'integration','strike-solve':'solve',
 'mesh-sample':'sample','pose-sample':'sample','candidate-build':'candidate',
 'sort-items':'item','shadow-tick':'iteration'
});
const WORK_KINDS=Object.freeze(Object.keys(WORK_UNITS));
const clone=structuredClone;
const call=(id,kind,children=[],options={})=>({type:'call',id,kind,children,outcome:options.outcome??'pass',order:0});
const work=(id,kind,amount=1,options={})=>({type:'work',id,kind,amount,optional:options.optional===true,final:options.final===true,outcome:options.outcome??'pass',order:0});
const unknown=id=>({type:'unknown',id,order:0});

function baseGraph(index,suffix=''){
 const s=id=>id+suffix,w=(id,kind,amount=1,options)=>work(s(id),kind,amount,options);
 const cases=[
  [call(s('step'),'step',[w('body','body-step'),w('ball','ball-step')]),call(s('final'),'goal-finalize',[w('final-body','body-step',1,{final:true})],{outcome:'final'})],
  [call(s('goal'),'goal-search',[call(s('candidate'),'candidate-search',[w('build','candidate-build'),w('clone-body','body-step'),w('clone-ball','ball-step')]),call(s('strike'),'touch-pass',[w('solve','strike-solve')])]),call(s('final'),'goal-finalize',[w('final','body-step',1,{final:true})],{outcome:'final'})],
  [call(s('clearance'),'collision-sweep',[w('mesh-a','mesh-sample',2),w('mesh-b','mesh-sample',2),w('mesh-c','mesh-sample',2)]),call(s('final'),'goal-finalize',[w('final','body-step',1,{final:true})],{outcome:'final'})],
  [call(s('audit'),'lifecycle-audit',[call(s('shadow'),'recovery-lifecycle-shadow',[w('tick-a','shadow-tick',3),w('pose','pose-sample',2),w('tick-b','shadow-tick',3),w('ball','ball-step')])]),call(s('final'),'goal-finalize',[w('final','body-step',1,{final:true})],{outcome:'final'})],
  [call(s('search'),'clearance-search',[w('candidate-a','candidate-build',2,{optional:true}),w('candidate-b','candidate-build',2,{optional:true}),w('sort','sort-items',3)]),call(s('final'),'goal-finalize',[w('final','candidate-build',2,{final:true})],{outcome:'final'})],
  [call(s('replan'),'observation-replan',[call(s('goal'),'goal-search',[w('body','body-step',2),w('collision','mesh-sample',2),w('pose','pose-sample')])]),call(s('final'),'goal-finalize',[w('final','ball-step',1,{final:true})],{outcome:'final'})],
  [call(s('step'),'step',[w('body-a','body-step',3),w('body-b','body-step',3),w('ball','ball-step')]),call(s('final'),'goal-finalize',[w('final','ball-step',2,{final:true})],{outcome:'final'})],
  [call(s('goal'),'goal-search',[w('candidate-a','candidate-build',2),w('body','body-step',2),w('candidate-b','candidate-build',2)]),call(s('final'),'goal-finalize',[w('final','candidate-build',1,{final:true})],{outcome:'final'})],
  [call(s('recovery'),'recovery-search',[w('pose-a','pose-sample',2),w('pose-b','pose-sample',2),w('strike','strike-solve'),w('shadow','shadow-tick',2)]),call(s('final'),'goal-finalize',[w('final','body-step',1,{final:true})],{outcome:'final'})],
  [call(s('goal'),'goal-search',[w('sort','sort-items',4),w('candidate','candidate-build'),w('mesh','mesh-sample')]),call(s('final'),'goal-finalize',[w('final','body-step',1,{final:true})],{outcome:'final'})],
  [call(s('goal'),'goal-search',[w('body','body-step'),w('reject','mesh-sample',1,{outcome:'reject'}),w('must-not-run','mesh-sample')]),call(s('must-not-finalize'),'goal-finalize',[w('final','body-step',1,{final:true})],{outcome:'final'})],
  [call(s('audit'),'lifecycle-audit',[w('shadow','shadow-tick'),w('boom','body-step',1,{outcome:'exception'}),w('must-not-run','ball-step')]),call(s('must-not-finalize'),'goal-finalize',[w('final','body-step',1,{final:true})],{outcome:'final'})],
  [call(s('goal'),'goal-search',[w('return','candidate-build',1,{outcome:'early'}),w('must-not-run','strike-solve')]),call(s('must-not-finalize'),'goal-finalize',[w('final','body-step',1,{final:true})],{outcome:'final'})],
  [call(s('goal'),'goal-search',[w('required','candidate-build',2),w('optional-a','candidate-build',2,{optional:true}),w('optional-b','body-step',2,{optional:true})]),call(s('final'),'goal-finalize',[w('final-candidate','candidate-build',2,{final:true}),w('final-body','body-step',2,{final:true})],{outcome:'final'})],
  [call(s('goal'),'goal-search',[w('candidate-a','candidate-build'),w('body-a','body-step'),w('ball-a','ball-step'),w('mesh','mesh-sample'),w('pose','pose-sample'),w('sort','sort-items'),w('candidate-b','candidate-build'),w('body-b','body-step')]),call(s('final'),'goal-finalize',[w('final','strike-solve',1,{final:true})],{outcome:'final'})],
  [unknown(s('unobservable-capability'))]
 ];
 return clone(cases[index]);
}

function canonicalRoots(recipe,view=0){
 const suffix=view===3?'-rigid':view===4?'-repeat':'';
 let roots=baseGraph(recipe.index,suffix);
 if(recipe.split==='holdout'&&recipe.index!==15){
  const tag=recipe.seed%29;
  roots=[call(`holdout-gate-${tag}`,'holdout-dispatch',roots)];
  if(recipe.index%4===0)roots.push(call(`holdout-probe-${tag}`,'holdout-probe'));
 }
 const stamp=nodes=>nodes.forEach((n,i)=>{n.order=i;if(n.children)stamp(n.children);});stamp(roots);
 if(view===2){
  const mirror=n=>{n.id=n.id.replace(/(^|-)a(?=-|$)/g,'$1L').replace(/(^|-)b(?=-|$)/g,'$1R');for(const c of n.children??[])mirror(c);};
  for(const root of roots)mirror(root);
 }
 if(view===1){
  const reverse=n=>{if(n.children){n.children.reverse();for(const c of n.children)reverse(c);}};
  roots.reverse();for(const root of roots)reverse(root);
 }
 return roots;
}

const ordered=nodes=>nodes.slice().sort((a,b)=>a.order-b.order||a.id.localeCompare(b.id));
function oraclePlan(recipe,view=0){
 const operations=[],stack=ordered(canonicalRoots(recipe,view)).map((node,i)=>({mode:'enter',node,path:`root/${i}:${node.id}`,callDepth:0})).reverse();
 while(stack.length){
  const q=stack.pop(),n=q.node;
  if(q.mode==='exit'){operations.push({type:'exit',id:n.id,kind:n.kind,path:q.path,callDepth:q.callDepth,outcome:n.outcome});continue;}
  if(n.type==='unknown'){operations.push({type:'unknown',id:n.id,path:q.path,callDepth:q.callDepth});continue;}
  if(n.type==='work'){operations.push({type:'work',id:n.id,kind:n.kind,amount:n.amount,path:q.path,callDepth:q.callDepth,optional:n.optional,final:n.final,outcome:n.outcome});continue;}
  const depth=q.callDepth+1;
  operations.push({type:'call',id:n.id,kind:n.kind,path:q.path,callDepth:depth});
  stack.push({mode:'exit',node:n,path:q.path,callDepth:depth});
  const children=ordered(n.children);
  for(let i=children.length-1;i>=0;i--)stack.push({mode:'enter',node:children[i],path:`${q.path}/${i}:${children[i].id}`,callDepth:depth});
 }
 return operations;
}

const emptyWork=()=>Object.fromEntries(WORK_KINDS.map(k=>[k,0]));
function framesFor(recipe,plan){
 const need=emptyWork(),reserve=emptyWork();
 for(const q of plan)if(q.type==='work'){need[q.kind]+=q.amount;if(q.final)reserve[q.kind]+=q.amount;}
 if(recipe.index===13){
  const available=emptyWork();for(const q of plan)if(q.type==='work'&&!q.optional)available[q.kind]+=q.amount;
  return [{work:available,reserve,maxCallDepth:4,trace:true,maxEntries:3}];
 }
 if(recipe.index===15)return [{work:emptyWork(),reserve:emptyWork(),maxCallDepth:4,trace:true,maxEntries:0}];
 const first=emptyWork(),second=emptyWork();
 for(const kind of WORK_KINDS){first[kind]=Math.floor(need[kind]*.55);second[kind]=need[kind]-first[kind];}
 return [
  {work:first,reserve:{...reserve},maxCallDepth:recipe.index===1?1:4,trace:true,maxEntries:3+(recipe.index%3)},
  {work:second,reserve:{...reserve},maxCallDepth:recipe.index===1?1:4,trace:true,maxEntries:3+(recipe.index%3)}
 ];
}

function materialize(recipe,view=0){
 if(!recipe||!['train','holdout'].includes(recipe.split)||!Number.isInteger(recipe.seed)||!Number.isInteger(recipe.index)||recipe.index<0||recipe.index>=16)return null;
 const plan=oraclePlan(recipe,view);
 return {id:recipe.id,split:recipe.split,seed:recipe.seed,index:recipe.index,view,roots:canonicalRoots(recipe,view),frames:framesFor(recipe,plan)};
}

const recipes=split=>Array.from({length:16},(_,index)=>({id:`${split}-${String(index+1).padStart(2,'0')}`,split,seed:(split==='train'?67231:190087)+index*7919,index}));
const baseline={perKind:0,phaseReserve:0,resume:0,recursiveBound:0,precharge:0};
const candidates=[
 {perKind:1,phaseReserve:0,resume:0,recursiveBound:0,precharge:0},
 {perKind:1,phaseReserve:1,resume:0,recursiveBound:0,precharge:0},
 {perKind:1,phaseReserve:1,resume:1,recursiveBound:0,precharge:0},
 {perKind:1,phaseReserve:1,resume:1,recursiveBound:1,precharge:1},
 {perKind:1,phaseReserve:1,resume:1,recursiveBound:1,precharge:0}
];
const task={
 id:'synthetic-observed-work-budget-envelope-v2',adapter:'adapters/multiresource-budget-envelope.cjs',
 evidence:'Public artificial pitchlab-observed-work/v2 aggregate-only budget-envelope validation. Uses only the eight exact observed primitive work kinds, keeps calls separate, never budgets with heterogeneous total, and exercises bounded trace/dropped telemetry, per-kind reserve, resume, recursion and precharge. Unknown observation fails closed. No game source, Sites/archive records, human measurements, technique labels, physical feasibility or runtime adoption claim.',
 baseline,training:recipes('train'),holdout:recipes('holdout'),candidates,batchSize:5,matrixShards:5,minImprovement:.001,maxHoldoutRegression:0
};

module.exports={WORK_UNITS,WORK_KINDS,task,materialize,oraclePlan,canonicalRoots,ordered};
