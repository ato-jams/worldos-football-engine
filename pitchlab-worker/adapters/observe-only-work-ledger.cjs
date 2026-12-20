'use strict';
const clone=structuredClone;
const stable=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const deepFreeze=x=>{if(x&&typeof x==='object'&&!Object.isFrozen(x)){for(const v of Object.values(x))deepFreeze(v);Object.freeze(x);}return x;};
const TYPES=['shallow-success','deep-success','sibling-fanout','loser-discard','nested-replan','body-reject','collision-reject','recovery-reject','clearance-reject','candidate-reject','body-exception','nested-exception','early-return','sibling-local-id','alias-mutation','no-work'];
function validProfile(p){return p&&['thread','precharge','retain','snapshot'].every(k=>[0,1].includes(p[k]));}
function validRecipe(r){return r&&typeof r.id==='string'&&r.id.length>0&&['train','holdout'].includes(r.split)&&Number.isInteger(r.seed)&&Number.isInteger(r.index)&&r.index>=0&&r.index<16;}
function unit(local,phase='candidate',children=[],outcome='pass'){return {local,phase,children,outcome};}
function graph(index,view){
 const mirror=view===2?'R':'L',suffix=(view===3?'-rigid':'')+(view===4?'-repeat':'');
 const leaf=(id,phase='candidate',outcome='pass')=>unit(id+suffix,phase,[],outcome);
 const cases=[
  [leaf('body','body')],
  [unit('body','body',[unit('collision','collision',[leaf('recovery','recovery')])])],
  [unit('root','body',[leaf('left-'+mirror,'candidate'),leaf('right-'+mirror,'candidate')])],
  [unit('root','body',[unit('loser','candidate',[leaf('clear','clearance')],'discard'),unit('winner','candidate',[leaf('recover','recovery')])])],
  [unit('root','body',[unit('replan','candidate',[leaf('collision','collision'),leaf('recovery','recovery')])])],
  [leaf('body','body','reject')],
  [unit('body','body',[leaf('collision','collision','reject')])],
  [unit('body','body',[unit('collision','collision',[leaf('recovery','recovery','reject')])])],
  [unit('body','body',[leaf('clearance','clearance','reject')])],
  [unit('body','body',[leaf('candidate','candidate','reject')])],
  [leaf('body','body','exception')],
  [unit('body','body',[unit('collision','collision',[leaf('recovery','recovery','exception')])])],
  [unit('body','body',[leaf('return','candidate','early')])],
  [unit('root','body',[leaf('same','candidate'),leaf('same','candidate')])],
  [unit('root','body',[leaf('alias','candidate')])],
  [],
 ];
 const roots=clone(cases[index]);
 if(view===1)for(const r of roots)r.children.reverse();
 return roots;
}
function execute(roots,profile){
 const root={entries:[]},calls=[],domain={status:'ok',selected:null,calls};
 const add=(ledger,entry)=>ledger.entries.push(entry);
 function visit(node,parentPath,ordinal,parentLedger){
  const path=parentPath+'/'+ordinal+':'+node.local;
  const own=profile.thread?parentLedger:{entries:[]};
  const checkpoint=own.entries.length;
  const entry={span:path,local:node.local,phase:node.phase};
  if(profile.precharge)add(own,entry);
  calls.push(path);
  let failure=false;
  try{
   const children=node.children.slice().sort((a,b)=>a.local.localeCompare(b.local)||a.phase.localeCompare(b.phase));
   for(const [i,child] of children.entries()){const childFailure=visit(child,path,i,own);failure||=childFailure;}
   if(node.outcome==='reject'){domain.status='rejected';failure=true;}
   else if(node.outcome==='discard'){failure=true;}
   else if(node.outcome==='early'){domain.status='early-return';failure=true;}
   else if(node.outcome==='exception')throw new Error('synthetic');
   if(!profile.precharge)add(own,entry);
  }catch{
   domain.status='exception';failure=true;
  }
  if(failure&&!profile.retain)own.entries.splice(checkpoint);
  return failure;
 }
 for(const [i,node] of roots.slice().sort((a,b)=>a.local.localeCompare(b.local)||a.phase.localeCompare(b.phase)).entries())visit(node,'root',i,root);
 if(roots.some(x=>x.children.some(c=>c.local.startsWith('winner'))))domain.selected='winner';
 return {root,domain};
}
function expected(recipe,view){return execute(graph(recipe.index,view),{thread:1,precharge:1,retain:1,snapshot:1});}
function run(profile,recipe,view){
 const x=execute(graph(recipe.index,view),profile),before=stable(x.domain);
 const snapshot=profile.snapshot?deepFreeze(clone(x.root)):x.root;
 const snapBefore=stable(snapshot);
 x.root.entries.push({span:'mutation',local:'mutation',phase:'diagnostic'});
 const detached=stable(snapshot)===snapBefore&&Object.isFrozen(snapshot)&&Object.isFrozen(snapshot.entries)&&snapshot.entries.every(Object.isFrozen);
 return {domain:x.domain,domainStable:stable(x.domain)===before,snapshot,detached};
}
const neutral=s=>s.replace(/-(rigid|repeat)/g,'').replace(/-(L|R)(?=\/|$)/g,'-side');
function canonical(rows){return rows.map(r=>({domain:{...r.domain,calls:r.domain.calls.map(neutral)},entries:r.snapshot.entries.map(e=>({span:neutral(e.span),local:neutral(e.local),phase:e.phase}))}));}
function evaluate(profile,recipe){
 if(!validProfile(profile)||!validRecipe(recipe))return {ok:false,loss:1e6,reason:'invalid-input'};
 const input=stable(recipe),rows=[],want=[];
 for(let view=0;view<5;view++){rows.push(run(profile,recipe,view));want.push(run({thread:1,precharge:1,retain:1,snapshot:1},recipe,view));}
 let violations=20*((1-profile.thread)+(1-profile.precharge)+(1-profile.retain)+(1-profile.snapshot));
 for(let i=0;i<rows.length;i++){
  if(stable(rows[i].domain)!==stable(want[i].domain)||!rows[i].domainStable)violations++;
  if(stable(rows[i].snapshot.entries)!==stable(want[i].snapshot.entries))violations++;
  if(!rows[i].detached)violations++;
 }
 const parity=stable(canonical(rows))===stable(Array(5).fill(canonical(rows)[0]));
 if(!parity)violations++;
 return {ok:stable(recipe)===input,loss:violations,reason:violations?'contract-violation':'ok',views:5,violations,domain:rows[0].domain,ledger:rows[0].snapshot.entries,detached:rows.every(x=>x.detached),parity};
}
module.exports={evaluate,run,graph,TYPES};
