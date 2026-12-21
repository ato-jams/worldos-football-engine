'use strict';
module.exports={
 training:Array.from({length:12},(_,i)=>({id:'leg-centerline-train-'+(i+1),family:0,seed:1234567+345678*i})),
 holdout:Array.from({length:12},(_,i)=>({id:'leg-centerline-holdout-'+(i+1),family:1,seed:92893712+2334933*i}))
};
