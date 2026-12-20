'use strict';
// Disjoint fixed artificial recipe families, not empirical data.
module.exports={
 training:Array.from({length:30},(_,index)=>({id:'normal-train-'+(index+1),family:0,index,seed:785293+791919*index})),
 holdout:Array.from({length:24},(_,i)=>({id:'normal-holdout-'+(i+1),family:1,index:i+100,seed:33449919+6712103*i}))
};
