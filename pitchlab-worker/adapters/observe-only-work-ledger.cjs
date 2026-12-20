'use strict';
const clone=structuredClone;
const stable=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const deepFreeze=x=>{if(x&&typeof x==='object'&&!Object.isFrozen(x)){for(const v of Object.values(x))deepFreeze(v);Object.freeze(x);}return x;};
const TYPES=['shallow-success','deep-success','sibling-fanout','loser-discard','nested-replan','body-reject','collision-reject','recovery-reject','clearance-reject','candidate-reject','body-exception','nested-exception','early-return','sibling-local-id','live-ledger-mutation','unknown-capability'];
function validProfile(p){return p&&['thread','precharge','retain','snapshot'].every(k=>[0,1].includes(p[k]));}
function validRecipe(r){return r&&typeof r.id==='string'&&r.id.length>0&&['train','holdout'].includes(r.split)&&Number.isInteger(r.seed)&&Number.isInteger(r.index)&&r.index>=0&&r.index<16;}
function unit(local,phase='candidate',children=[],outcome='pass'){return {local,phase,children,outcome};}
function graph(recipe,view){
 const {index,split,seed}=recipe,mirror=view===2?'R':'L',suffix=(view===3?'-rigid':'')+(view===4?'-repeat':'');
 const leaf=(id,phase='candidate',outcome='pass')=>unit(id+suffix,phase,[],outcome);
 const cases=[
  [leaf('body','body')],
  [unit('body','body',[unit('collision','collision',[leaf('recovery','recovery')])])],
  [unit('root','body',[leaf('left-'+mirror),leaf('right-'+mirror)])],
  [unit('root','body',[unit('loser','candidate',[leaf('clear','clearance')],'discard'),unit('winner','candidate',[leaf('recover','recovery')])])],
  [unit('root','body',[unit('replan','candidate',[leaf('collision','collision'),leaf('recovery','recovery')])])],
  [leaf('body','body','reject')],
  [unit('body','body',[leaf('collision','collision','reject')])],
  [unit('body','body',[unit('collision','collision',[leaf('recovery','recovery','reject')])])],
  [unit('body','body',[leaf('clearance','clearance','reject')])],
  [unit('body','body',[leaf('candidate','candidate','reject')])],
  [leaf('body','body','exception')],
  [unit('body','body',[unit('collision','collision',[leaf('recovery','recovery','exception')])])],
  [unit('body','body',[leaf('00-return','candidate','early'),leaf('99-must-not-run','candidate')])],
  [unit('root','body',[leaf('same'),leaf('same')])],
  [unit('root','body',[Object.assign(leaf('aliased-payload'),{meta:{marker:'initial'}})])],
  [unit('unknown-'+split+'-'+(seed%17),'capability',[],'unknown')],
 ];
 let roots=clone(cases[index]);
 if(split==='holdout'&&index!==15){
  const tag=seed%17;
  roots=roots.map((node,i)=>unit('holdout-gate-'+tag+'-'+i,'dispatch',[node]));
  if(index%3===0)roots.push(leaf('holdout-probe-'+tag,'candidate'));
 }
 if(view===1){
  const reverse=n=>{n.children.reverse();for(const c of n.children)reverse(c);};
  roots.reverse();for(const root of roots)reverse(root);
 }
 return roots;
}
const ordered=nodes=>nodes.slice().sort((a,b)=>a.local.localeCompare(b.local)||a.phase.localeCompare(b.phase));
function execute(roots,profile){
 const root={entries:[]},calls=[],domain={status:'ok',selected:null,calls};
 function visit(node,parentPath,ordinal,parentLedger){
  if(node.outcome==='unknown'){domain.status='unknown-capability';return {failure:false,stop:false};}
  const path=parentPath+'/'+ordinal+':'+node.local,own=profile.thread?parentLedger:{entries:[]},checkpoint=own.entries.length;
  const entry={span:path,local:node.local,phase:node.phase,...(node.meta?{meta:node.meta}:{})};
  if(profile.precharge)own.entries.push(entry);
  calls.push(path);
  if(node.local.startsWith('winner'))domain.selected='winner';
  let failure=false,stop=false;
  try{
   for(const [i,child] of ordered(node.children).entries()){
    const result=visit(child,path,i,own);failure||=result.failure;
    if(result.stop){stop=true;break;}
   }
   if(node.outcome==='reject'){domain.status='rejected';failure=true;}
   else if(node.outcome==='discard')failure=true;
   else if(node.outcome==='early'){domain.status='early-return';failure=true;stop=true;}
   else if(node.outcome==='exception')throw new Error('synthetic');
   if(!profile.precharge)own.entries.push(entry);
  }catch{domain.status='exception';failure=true;}
  if(failure&&!profile.retain)own.entries.splice(checkpoint);
  return {failure,stop};
 }
 for(const [i,node] of ordered(roots).entries()){const result=visit(node,'root',i,root);if(result.stop)break;}
 return {root,domain};
}
function oracle(roots){
 const entries=[],calls=[],domain={status:'ok',selected:null,calls};
 function visit(node,parentPath,ordinal){
  if(node.outcome==='unknown'){domain.status='unknown-capability';return {failure:false,stop:false};}
  const path=parentPath+'/'+ordinal+':'+node.local;
  entries.push({span:path,local:node.local,phase:node.phase,...(node.meta?{meta:clone(node.meta)}:{})});calls.push(path);
  if(node.local.startsWith('winner'))domain.selected='winner';
  let failure=false,stop=false;
  for(const [i,child] of ordered(node.children).entries()){
   const result=visit(child,path,i);failure||=result.failure;
   if(result.stop){stop=true;break;}
  }
  if(node.outcome==='reject'){domain.status='rejected';failure=true;}
  else if(node.outcome==='discard')failure=true;
  else if(node.outcome==='early'){domain.status='early-return';failure=true;stop=true;}
  else if(node.outcome==='exception'){domain.status='exception';failure=true;}
  return {failure,stop};
 }
 for(const [i,node] of ordered(roots).entries()){const result=visit(node,'root',i);if(result.stop)break;}
 return {domain,entries};
}
function run(profile,recipe,view){
 const roots=graph(recipe,view),x=execute(roots,profile),before=stable(x.domain);
 const snapshot=profile.snapshot?deepFreeze(clone(x.root)):x.root,snapBefore=stable(snapshot);
 const mutate=n=>{if(n.meta)n.meta.marker='post-run-mutation';for(const c of n.children)mutate(c);};
 for(const root of roots)mutate(root);
 x.root.entries.push({span:'mutation',local:'mutation',phase:'diagnostic'});
 const detached=stable(snapshot)===snapBefore&&Object.isFrozen(snapshot)&&Object.isFrozen(snapshot.entries)&&snapshot.entries.every(Object.isFrozen);
 return {domain:x.domain,domainStable:stable(x.domain)===before,snapshot,detached};
}
const neutral=s=>s.replace(/-(rigid|repeat)/g,'').replace(/-(L|R)(?=\/|$)/g,'-side');
function canonical(rows){return rows.map(r=>({domain:{...r.domain,calls:r.domain.calls.map(neutral)},entries:r.snapshot.entries.map(e=>({span:neutral(e.span),local:neutral(e.local),phase:e.phase}))}));}
function distance(a,b){let n=Math.abs(a.length-b.length);for(let i=0;i<Math.min(a.length,b.length);i++)if(stable(a[i])!==stable(b[i]))n++;return n;}
function evaluate(profile,recipe){
 if(!validProfile(profile)||!validRecipe(recipe))return {ok:false,loss:1e6,reason:'invalid-input'};
 const input=stable(recipe),rows=[],wants=[];
 for(let view=0;view<5;view++){const roots=graph(recipe,view);rows.push(run(profile,recipe,view));wants.push(oracle(roots));}
 let violations=0;
 for(let i=0;i<rows.length;i++){
  if(stable(rows[i].domain)!==stable(wants[i].domain)||!rows[i].domainStable)violations+=10;
  violations+=distance(rows[i].snapshot.entries,wants[i].entries);
  if(!rows[i].detached)violations++;
 }
 const normalized=canonical(rows),parity=stable(normalized)===stable(Array(5).fill(normalized[0]));
 if(!parity)violations+=10;
 return {ok:stable(recipe)===input,loss:violations,reason:violations?'contract-violation':'ok',views:5,violations,domain:rows[0].domain,ledger:rows[0].snapshot.entries,detached:rows.every(x=>x.detached),parity};
}
module.exports={evaluate,run,graph,oracle,TYPES};
