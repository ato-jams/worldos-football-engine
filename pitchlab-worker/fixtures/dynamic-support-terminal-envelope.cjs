'use strict';
module.exports={
 training:Array.from({length:16},(_,i)=>({id:'dynamic-terminal-train-'+(i+1),family:0,index:i,seed:792541+283513*i})),
 holdout:Array.from({length:16},(_,i)=>({id:'dynamic-terminal-holdout-'+(i+1),family:1,index:100+i,seed:71364521+2149843*i}))
};
