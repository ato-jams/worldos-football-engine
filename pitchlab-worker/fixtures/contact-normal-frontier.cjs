'use strict';
const base={hip:[0,0],hipV:[.05,0],shoe:[-.13,.02],shoeV:[.1,0],landing:[-.05,.03],landingV:[0,0],
 ball:[.37,.00],ballV:[.12,0],goal:[1.30,0],other:[.02,-.28],otherV:[0,0],
 axes:[.12,.055],otherAxes:[.12,.055],yaw:0,otherYaw:0,spin:0,m:.43,mf:2.4,r:.11,mu:.45,e:.35,
 tMin:.20,tMax:.64,rMin:.25,rMax:.75,reach:.80,speed:4.1,accel:75,jerk:1900};
const f=(id,p={})=>({id,...structuredClone(base),...p});
const training=[
 f('forward-near'),
 f('moving-forward',{ballV:[.5,.04],goal:[1.65,.28],spin:3,shoeV:[.25,-.05],hipV:[.12,.04]}),
 f('left-redirection',{ball:[.34,.11],ballV:[.30,-.22],goal:[.75,1.10],shoe:[-.10,-.04],landing:[-.03,.09],other:[.04,-.29],mu:.68}),
 f('diagonal-brake',{ball:[.26,-.08],ballV:[-.65,.25],goal:[.20,.00],shoe:[-.27,-.15],other:[.10,.23],landing:[-.19,-.10]}),
 f('lateral-from-rest',{ball:[.25,.20],ballV:[0,0],goal:[.30,.75],shoe:[.00,-.05],landing:[.03,-.09],other:[-.23,-.07],mu:.62}),
 f('inside-lane',{ball:[.32,.09],ballV:[.05,0],goal:[1.08,.12],other:[-.02,-.037],shoe:[-.24,.01],landing:[-.26,.10],mu:.75}),
 f('right-clearance',{ball:[.29,-.13],ballV:[.2,.07],goal:[1.02,-.45],shoe:[-.17,-.19],other:[-.01,.055],landing:[-.19,-.18],mu:.65}),
 f('low-friction',{ball:[.37,.05],ballV:[.26,-.01],goal:[1.23,.13],mu:.14,shoe:[-.12,.06],other:[.03,-.23]}),
 f('spin-opposite',{ball:[.32,.07],ballV:[.16,.09],goal:[1.40,.12],spin:-9,other:[-.01,-.24],mu:.42}),
 f('fast-move-recovery',{ball:[.29,.02],ballV:[.55,0],goal:[2.35,.30],shoeV:[.25,.05],hipV:[.3,.06],tMin:.18,tMax:.5,rMin:.18,rMax:.57,reach:.92}),
 f('tiny-impulse',{ball:[.33,0],ballV:[.15,0],goal:[.27,.04],shoe:[-.10,.06],mu:.33,e:.15}),
 f('zero-cone',{ball:[.36,.02],goal:[1.2,.04],mu:0,other:[.02,-.31]}),
 f('support-cross-forbidden',{other:[-.13,.02],ball:[.36,.10]}),
 f('initial-ball-overlap',{shoe:[.19,0],ball:[.25,0]}),
 f('unreachable-target',{ball:[1.2,.40],ballV:[.12,0],goal:[2.1,.4],reach:.49}),
 f('no-impulse',{goal:[.12,0]}),
 // Added training only: ball near reachable edge with oblique target, and
 // distinct boundaries of friction, spin, initial approach and support.
 // The 16 original holdout fixtures remain byte-equivalent.
 f('reach-oblique-normal-witness',{hipV:[0,0],shoe:[.17,.18],shoeV:[0,0],ball:[.67,.4],ballV:[0,0],goal:[1,0],landing:[.19,.18],other:[-.1,-.2],mu:.8,reach:.59,rMin:.18,rMax:.6}),
 f('reach-oblique-cone-narrow',{hipV:[0,0],shoe:[.17,.18],shoeV:[0,0],ball:[.67,.4],ballV:[0,0],goal:[1,0],landing:[.19,.18],other:[-.1,-.2],mu:.16,reach:.59,rMin:.18,rMax:.6}),
 f('reach-oblique-moving',{hipV:[.26,.08],shoe:[.10,.12],shoeV:[.1,.06],ball:[.59,-.30],ballV:[.21,-.07],goal:[1.11,.04],landing:[.11,.14],other:[-.09,.30],mu:.65,reach:.57,rMin:.18,rMax:.6}),
 f('reach-oblique-infeasible',{hipV:[-.1,0],shoe:[.12,-.12],ball:[.63,-.40],ballV:[.15,-.04],goal:[.96,.23],landing:[.09,-.14],other:[-.09,.26],mu:.85,reach:.54}),
 f('support-oblique-near',{shoe:[-.2,-.04],ball:[.34,.12],ballV:[.08,.03],goal:[.7,.61],other:[.055,-.08],otherYaw:.29,landing:[-.15,-.18],mu:.8}),
 f('support-moving-cross',{shoe:[-.29,.16],shoeV:[.04,-.1],ball:[.33,.14],ballV:[.12,.03],goal:[1.2,.4],other:[-.12,-.04],otherV:[.08,.23],otherYaw:-.6,landing:[-.24,.20],mu:.66}),
 f('support-moving-safe-lane',{shoe:[-.17,-.06],shoeV:[.2,-.09],ball:[.33,.08],ballV:[.21,.14],goal:[.94,.42],other:[.08,-.29],otherV:[.08,-.05],otherYaw:.32,landing:[-.14,-.1],mu:.41}),
 f('negative-spin-cone-limit',{shoe:[-.13,.03],ball:[.32,.04],ballV:[.5,-.06],goal:[.86,.29],spin:-15,mu:.28,e:.22}),
 f('positive-spin-cone-limit',{shoe:[-.08,.14],ball:[.32,.15],ballV:[.48,-.08],goal:[.78,-.38],spin:16,mu:.21,e:.41}),
 f('nearzero-friction',{shoe:[-.12,-.03],ball:[.32,.05],ballV:[.15,0],goal:[1.0,.2],mu:1e-5,spin:-4}),
 f('tiny-moving-impulse',{shoe:[-.02,.07],ball:[.28,.03],ballV:[.31,.17],goal:[.312,.168],mu:.43,spin:2}),
 f('preapproach-close',{shoe:[.11,-.005],shoeV:[.18,.08],ball:[.354,.04],ballV:[.31,.12],goal:[.91,.27],tMin:.07,tMax:.34,rMin:.17,rMax:.51,mu:.52}),
 f('fast-recovery-brake',{shoe:[-.18,.04],shoeV:[.52,.08],ball:[.34,.04],ballV:[.32,-.09],goal:[1.85,.31],landing:[-.11,.07],tMin:.22,tMax:.47,rMin:.13,rMax:.34,accel:58,jerk:1400}),
 f('slow-recovery-brake',{shoe:[-.06,.06],shoeV:[.13,.02],ball:[.34,.09],ballV:[.22,-.02],goal:[.7,.04],landing:[-.05,.07],tMin:.15,tMax:.38,rMin:.24,rMax:.66,accel:57,jerk:1800}),
 f('near-spherical-shoe',{axes:[.075,.065],otherAxes:[.09,.07],shoe:[-.12,.05],ball:[.33,.005],ballV:[.3,.13],goal:[.86,-.45],mu:.55,otherYaw:.61}),
 f('large-radius-low-restitution',{axes:[.11,.041],r:.13,e:.03,shoe:[-.12,-.055],ball:[.36,-.08],ballV:[.17,.03],goal:[1.02,-.28],mu:.57,m:.4,mf:2.6})
];
const holdout=[
 f('held-alternate-forward',{ball:[.39,-.025],ballV:[.29,-.06],goal:[1.48,.15],shoe:[-.19,-.10],shoeV:[.31,.08],spin:1.4,m:.41,mf:1.9,e:.28,mu:.51}),
 f('held-oblique-left',{ball:[.23,.17],ballV:[.03,-.18],goal:[.58,.91],shoe:[-.02,-.14],landing:[.01,-.12],other:[-.29,-.08],m:.45,r:.108,mu:.72}),
 f('held-reversal',{ball:[.16,-.21],ballV:[-.07,.29],goal:[-.26,-.82],shoe:[.22,.08],landing:[.19,.09],other:[-.01,.11],mu:.52,spin:4.4}),
 f('held-rolling-side',{ball:[.38,-.12],ballV:[.41,.14],goal:[1.16,-.36],shoe:[-.18,-.11],other:[-.06,.03],landing:[-.17,-.11],mu:.32}),
 f('held-constrained-patch',{ball:[.27,.13],ballV:[.14,-.10],goal:[.89,.21],shoe:[-.17,.08],other:[-.045,-.04],landing:[-.16,.13],mu:.79}),
 f('held-moving-hip',{ball:[.40,.07],ballV:[.67,.11],goal:[1.73,-.24],hipV:[.4,-.13],shoeV:[.27,-.18],otherV:[.12,-.05],reach:.92,rMax:.81,mf:3.1,spin:5}),
 f('held-low-slip',{ball:[.32,-.08],ballV:[.36,-.17],goal:[.86,-.71],shoe:[-.08,.04],other:[.16,.16],landing:[-.06,.03],mu:.19,e:.21}),
 f('held-heavy-proxy',{ball:[.37,.01],ballV:[.18,0],goal:[1.05,.27],spin:-6.3,m:.48,mf:3.6,r:.113,mu:.36,e:.43}),
 f('held-narrow-shoe',{axes:[.105,.042],otherAxes:[.138,.057],otherYaw:.38,ball:[.36,.10],ballV:[.31,-.03],goal:[1.24,.23],shoe:[-.16,.04],landing:[-.14,.07],other:[.015,-.14],mu:.48}),
 f('held-larger-shoe',{axes:[.147,.062],ball:[.43,-.06],ballV:[.16,.04],goal:[1.38,-.43],shoe:[-.14,-.08],other:[-.06,.145],landing:[-.11,-.08],mu:.57}),
 f('held-time-budget',{tMin:.145,tMax:.315,rMin:.22,rMax:.41,ball:[.25,.03],ballV:[.06,0],goal:[.92,.10],shoe:[-.12,.03],landing:[-.10,.06],jerk:2400,accel:90}),
 f('held-small-dv',{ball:[.35,.04],ballV:[.22,.08],goal:[.37,.10],mu:.26,spin:-1.2}),
 f('held-too-fast',{shoeV:[4.3,0],speed:4.1,ball:[.32,.04]}),
 f('held-late-outside',{ball:[.88,-.28],ballV:[.36,-.13],goal:[1.25,-.31],reach:.62}),
 f('held-recovery-blocked',{ball:[.39,.02],goal:[1.22,.11],other:[-.05,.03],landing:[-.05,.03],otherV:[.01,-.02]}),
 f('held-zero-needed',{goal:[.28,-.21],ballV:[.28,-.21],spin:1.2})
];
// 24 purposeful profiles, not the full redundant 4^3 Cartesian product.
// Axes isolated first, then paired/intermediate and joint coarse/fine.
const candidates=[
 [9,1,1],[17,1,1],[33,1,1],[5,5,1],[5,9,1],[5,17,1],[5,1,3],[5,1,5],[5,1,9],
 [9,5,1],[17,9,1],[33,17,1],[9,1,3],[17,1,5],[33,1,9],
 [5,5,3],[5,9,5],[5,17,9],[9,5,3],[17,9,5],[33,17,9],[33,5,3],[9,17,3],[9,5,9]
].map(([times,normals,recoveries])=>({times,normals,recoveries}));
const task={id:'synthetic-contact-normal-time-recovery-frontier',adapter:'adapters/contact-normal-frontier.cjs',
 evidence:'Artificial planar fixed-orientation ellipse shoe, free translating/rotating ball, independent forward Coulomb impulse and continuous Bernstein bound proof for precontact and recoil recovery. Joint target-normal/time/recovery grids. Physical and computational screening only; no human-measured or protected Sites data.',
 baseline:{times:5,normals:1,recoveries:1},training,holdout,candidates,batchSize:24,minImprovement:.001,maxHoldoutRegression:1e-7};
module.exports=task;
