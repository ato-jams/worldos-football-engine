'use strict';
// Fixed independent synthetic recipe seeds, not measured data.
const training=Array.from({length:56},(_,i)=>({id:'train-'+(i+1),family:0,index:i,seed:1939101+700001*i}));
const holdout=Array.from({length:48},(_,i)=>({id:'holdout-'+(i+1),family:1,index:130+i,seed:8803157+1900013*i}));
module.exports={training,holdout};
