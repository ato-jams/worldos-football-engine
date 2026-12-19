'use strict';
// Pure artificial fixtures for scheduler plumbing tests only, not physics evidence.
exports.evaluate=(p,c)=>{
 if(c.throwOn===p.x)throw Error('injected adapter failure');
 return {ok:p.x!==c.rejectOn,loss:(p.x-c.target)**2,measurements:{value:p.x,tag:c.id}};
};
