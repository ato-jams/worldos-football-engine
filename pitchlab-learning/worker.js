'use strict';
// The shared engine also exposes a legacy window namespace.
self.window=self;
importScripts('/duel/free-engine.js','./runtime.js');
const L=self.PitchLabLearning;
const mean=a=>a.reduce((s,x)=>s+x.reward,0)/a.length;
const summary=a=>({episodes:a.length,reward:mean(a),wins:a.filter(x=>x.outcome===(x.spec.actor?'goal_b':'goal_a')).length,losses:a.filter(x=>x.outcome===(x.spec.actor?'goal_a':'goal_b')).length,outs:a.filter(x=>x.outcome==='outside').length,timeouts:a.filter(x=>x.outcome==='timeout').length,advance:a.reduce((s,x)=>s+x.self.advance-x.self.retreat,0)/a.length,guard:a.every(x=>x.guard)});
let busy=false;
self.onmessage=({data:m})=>{
 if(busy)return;busy=true;
 try{
  if(!L.valid(m.model))throw Error('Invalid model');
  let model=m.model,done=0,total=0;
  const progress=(phase,result)=>{done++;self.postMessage({type:'progress',done,total,phase,last:{outcome:result.outcome,reward:result.reward,guard:result.guard}})};
  const batch=(specs,w,op,phase)=>specs.map(s=>{const r=L.episode(s,w,op);progress(phase,r);return r});
  if(m.type==='train'){
   if(![1,2,3,5].includes(m.generations)||![1,2,3].includes(m.pairs))throw Error('Invalid budget');
   total=m.generations*(2*m.pairs*4+4);
   for(let g=0;g<m.generations;g++){
    let gen=model.generation+1,state=(0x3459ac31^Math.imul(gen-1,0x85ebca6b))>>>0;
    const random=()=>{state=(Math.imul(state,1664525)+1013904223)>>>0;return (state+.5)/4294967296};
    const gaussian=()=>Math.sqrt(-2*Math.log(random()))*Math.cos(2*Math.PI*random());
    const seeds=gen===1?[4,29]:[4+(gen*37)%290,301+(gen*47)%290];
    const cases=seeds.flatMap(seed=>[0,1].map(actor=>({seed,actor})));
    const base=model.weights.slice(),grad=Array(L.N).fill(0);let failures=0;
    for(let i=0;i<m.pairs;i++){
     const e=Array.from({length:L.N},gaussian),plus=base.map((x,k)=>x+.14*e[k]),minus=base.map((x,k)=>x-.14*e[k]);
     const P=batch(cases,plus,base,'探索'),M=batch(cases,minus,base,'探索');
     failures+=P.concat(M).filter(r=>!r.guard).length;
     const d=mean(P)-mean(M);for(let k=0;k<L.N;k++)grad[k]+=d*e[k];
    }
    const norm=Math.hypot(...grad),w=norm>1e-12?base.map((x,k)=>Math.max(-1,Math.min(1,x+.09*grad[k]/norm))):base;
    const result=summary(batch(cases,w,null,'候補確認'));
    if(!result.guard)throw Error('物理ガードに不合格。今回の世代は保存しません。');
    model={...model,generation:gen,totalEpisodes:model.totalEpisodes+2*m.pairs*4+4,weights:w,last:{...result,invalidExplorations:failures}};
    self.postMessage({type:'checkpoint',model,done,total});
   }
   self.postMessage({type:'done',done,total});
  }else if(m.type==='evaluate'){
   if(model.generation<1)throw Error('学習候補がありません');
   const hold=[{seed:701,actor:0},{seed:701,actor:1},{seed:718,actor:0},{seed:718,actor:1},{seed:933,actor:0,types:['fast','defensive']},{seed:933,actor:1,types:['fast','defensive']},{seed:822,actor:0,round:1},{seed:822,actor:1,round:1}];
   total=hold.length*2;
   const base=summary(batch(hold,null,null,'従来CPU')),learned=summary(batch(hold,model.weights,null,'学習候補'));
   self.postMessage({type:'evaluation',generation:model.generation,baseline:base,learned,done,total});
   self.postMessage({type:'done',done,total});
  }else throw Error('Unknown command');
 }catch(e){self.postMessage({type:'error',message:String(e?.message||e)})}
 finally{busy=false}
};
