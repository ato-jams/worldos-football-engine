'use strict';
// Independent artificial rigid-shoe recovery. No Sites source or measured
// data. The obstacle is a synthetic ball following the baseline shoe,
// separated by a fixed lateral and vertical offset.
const {curve}=require('./late-shoe-braking.cjs');
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,s)=>a.map(x=>x*s);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),norm=a=>Math.hypot(...a);
const diffs=(p,c)=>p.slice(0,p.length-c.length+1).map((_,i)=>c.reduce((s,x,j)=>add(s,mul(p[i+j],x)),[0,0,0]));
const st=[[-1,1],[1,-2,1],[-1,3,-3,1]];
function evaluate(profile,f){
 const s=curve(f),points=(row,r)=>add(row.p,[r*Math.cos(row.a),r*Math.sin(row.a),0]);
 const radii=[-f.heel,0,f.toe],pts=s.map(row=>radii.map(r=>points(row,r)));
 const ball=s.map((row,i)=>add(pts[i][0],[0,f.side*(f.radius+f.gap),.012]));
 function gap(i,row){
  const h=points(row,-f.heel),t=points(row,f.toe),v=sub(t,h),w=sub(ball[i],h);
  const u=Math.max(0,Math.min(1,dot(v,w)/dot(v,v)));
  return norm(sub(w,mul(v,u)))-f.radius;
 }
 // Ensure each artificial ball is outside the shoe even as it turns:
 // use the perpendicular to the actual shoe angle.
 s.forEach((row,i)=>{ball[i]=add(pts[i][0],[-Math.sin(row.a)*f.side*(f.radius+f.gap),Math.cos(row.a)*f.side*(f.radius+f.gap),.012]);});
 const stats=path=>radii.map(r=>st.map(c=>{
  const d=diffs(path.map(row=>points(row,r)),c);
  return [Math.max(...d.map(norm)),d.reduce((a,v)=>a+dot(v,v),0)];
 }));
 const data=radii.map(r=>st.map(c=>diffs(s.map(row=>points(row,r)),c)));
 const base=stats(s);
 const physical=path=>({floor:Math.min(...path.map(p=>p.p[2])),
   clearance:Math.min(...path.map((p,i)=>gap(i,p))),
   rigid:Math.max(...path.map(p=>Math.abs(norm(sub(points(p,f.toe),points(p,-f.heel)))-f.toe-f.heel)))});
 const safety=physical(s);let after=base,path=s,move=0;
 if(profile.amplitude>0){
  const modes=[[.05,.7],[.15,.95],[.33,.97],[.1,.55],[.08,.92]].map(([a,b])=>s.map((_,k)=>{
   const first=Math.max(2,Math.ceil(a*f.n)),last=Math.min(f.n-2,Math.floor(b*f.n));
   const u=(k-first)/(last-first);return last>first&&u>0&&u<1?64*u**3*(1-u)**3:0;
  }));
  const basis=st.map(c=>modes.map(v=>v.slice(0,v.length-c.length+1).map((_,i)=>c.reduce((sum,val,j)=>sum+val*v[i+j],0))));
  function gradient(v,order,from,to){
   return modes.flatMap((_,m)=>[0,1,2].map(a=>v.slice(from,to).reduce((sum,p,j)=>sum+p[a]*basis[order][m][from+j],0)));
  }
  const normal=g=>norm(g)>1e-18?mul(g,1/norm(g)):null;
  const peak=data[0][1].map(norm),i=peak.indexOf(Math.max(...peak)),goal=normal(gradient(data[0][1],1,i,i+1));
  let g=[];const push=v=>{const u=normal(v);if(u)g.push(u);};
  data.forEach(point=>point.forEach((v,o)=>{
   push(gradient(v,o,0,v.length));
   const max=Math.max(...v.map(norm));
   v.forEach((d,k)=>{if(norm(d)>=max*.999)push(gradient(v,o,k,k+1));});
  }));
  s.forEach((row,k)=>{
   if(gap(k,row)>.006)return;
   const axes=[0,1,2].map(a=>{const d=[0,0,0];d[a]=1e-5;
    return -(gap(k,{...row,p:add(row.p,d)})-gap(k,{...row,p:sub(row.p,d)}))/2e-5;});
   push(modes.flatMap(m=>mul(axes,m[k])));
  });
  if(goal){
   let dir=mul(goal,-1);
   for(let iter=0;iter<profile.iterations;iter++)for(const u of g){const violation=dot(dir,u)+profile.margin;if(violation>0)dir=sub(dir,mul(u,violation));}
   const offset=s.map((_,k)=>[0,1,2].map(a=>modes.reduce((sum,v,m)=>sum+v[k]*dir[m*3+a],0)));
   const scale=Math.max(...offset.map(norm));
   if(scale>1e-10&&dot(dir,goal)<-1e-4){
    const candidate=s.map((p,k)=>({...p,p:add(p.p,mul(offset[k],profile.amplitude/scale))}));
    const a=stats(candidate),guards=physical(candidate);
    if(a[0][1][0]<base[0][1][0]&&guards.clearance>=0&&guards.floor>=-1e-10&&guards.rigid<1e-10&&a.every((r,i)=>r.every((d,j)=>d.every((x,k)=>x<=base[i][j][k]+1e-13)))){
     path=candidate;after=a;move=profile.amplitude;
    }
   }
  }
 }
 const guard=physical(path),fixed=path.every((p,i)=>p.a===s[i].a&&(i>2&&i<s.length-3||norm(sub(p.p,s[i].p))===0));
 return {ok:fixed&&guard.floor>=-1e-10&&guard.clearance>=0&&guard.rigid<1e-10&&move<=.006,loss:after[0][1][0]*480**2,metrics:after,fixed,move,...guard,baselineClearance:safety.clearance};
}
module.exports={evaluate};
