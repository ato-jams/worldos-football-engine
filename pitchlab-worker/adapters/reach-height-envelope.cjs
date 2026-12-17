'use strict';
// Synthetic sagittal-plane reach bound, relative hip/ankle coordinates.
function evaluate(profile,fixture){
 const {hz,samples,reach,windows,dropBudget}=fixture,span=profile.span;
 if(!Number.isInteger(span)||span<0||span>64||!(hz>0))throw RangeError('window');
 const required=Array.from({length:samples},(_,k)=>Math.max(0,...windows.map(({center,width,excursion,base,vertical})=>{
  const x=base+excursion*Math.max(0,1-Math.abs(k-center)/width);
  if(x>=reach)throw RangeError('infeasible horizontal separation');
  return vertical-Math.sqrt(reach**2-x**2);
 })));
 const expanded=required.map((_,k)=>Math.max(...required.slice(Math.max(0,k-2*span),k+2*span+1)));
 const smooth=a=>a.map((_,k)=>{
  let sum=0;for(let j=k-span;j<=k+span;j++)sum+=a[j]||0;
  return sum/(2*span+1);
 });
 const drop=smooth(smooth(expanded)),peak=Math.max(...drop),shortfall=Math.max(...required.map((v,k)=>v-drop[k]));
 let peakAcc=0;for(let k=2;k<samples;k++)peakAcc=Math.max(peakAcc,Math.abs(drop[k]-2*drop[k-1]+drop[k-2])*hz**2);
 const area=drop.reduce((a,b)=>a+b,0)/hz;
 return {ok:shortfall<1e-10&&peak<=dropBudget&&drop[0]===0&&drop[1]===0&&drop.at(-1)===0&&drop.at(-2)===0,loss:peakAcc+30*area,peakAcc,area,peak,shortfall};
}
module.exports={evaluate};
