'use strict';
const fs=require('node:fs'),{performance}=require('node:perf_hooks');
const {train}=require('./checkpoint.cjs'),{evaluate}=require('./evaluate.cjs'),{createParallel}=require('./parallel.cjs');
async function window(file,report,budgetMs,count){
 if(!file||!report||!Number.isInteger(budgetMs)||budgetMs<1||budgetMs>60000)throw Error('Invalid window');
 const driver=createParallel(count),start=performance.now();
 let estimate=0,last;
 try{
  do{
   const t=performance.now();last=await train(file,{init:!fs.existsSync(file),driver});
   estimate=Math.max(estimate,performance.now()-t);
   console.log(JSON.stringify(last));
  }while(performance.now()-start+estimate+500<budgetMs);
  const e=await evaluate(file,driver);
  fs.writeFileSync(report,JSON.stringify(e)+'\n');
  console.log(JSON.stringify({threads:driver.count,windowMs:Math.round(performance.now()-start),generation:last.generation}));
 }finally{await driver.close()}
}
if(require.main===module)window(process.argv[2],process.argv[3],Number(process.argv[4]),process.argv[5]===undefined?undefined:Number(process.argv[5])).catch(e=>{console.error(e);process.exitCode=1});
module.exports={window};
