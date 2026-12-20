'use strict';
// Frozen independently seeded artificial recipe families. No measurements.
module.exports={
 training:Array.from({length:24},(_,index)=>({id:'prepared-train-'+(index+1),family:0,index,seed:383923+219617*index})),
 holdout:Array.from({length:24},(_,i)=>({id:'prepared-holdout-'+(i+1),family:1,index:i+200,seed:73911399+3919277*i}))
};
