# Artificial continuous planar support force / CoP and pitch impulse

This independent task is a reduced artificial model of an interval AFTER an impact. It is not the deployed physics, full human support, or a measured force limit. No human records, private source, or game UI are included.

Fixed floor span [left,right], planar constant COM height z, normal N=m*9.81, no support topology change, no yaw, no other force/torque. Force F and pressure centre p interpolate affinely in time from continuous given values F0,p0 to unknown F1,p1 over duration T. Conditions require |F|<=mu*N, p inside support, finite endpoint force rate, and finite per-point normal rate. Two separated points carry N(1-w),N*w with w=(p-left)/(right-left); each tangential force equals that point's normal times F/N. These satisfy point friction all along the interval, since the total cone and pressure bounds are convex and F,p are affine. The maximum normal slew is equivalent to max CoP slew = maxPointNormalRate*(right-left)/N. The model does not assert any physical human slew value.

The COM follows m*x''=F, giving

    x(t) = x0 + v0*t + F0*t^2/(2*m) + (F1-F0)*t^3/(6*m*T)
    Jx = T*(F0+F1)/2
    M_y(t) = N*(x(t)-p(t))-z*F(t)
    L1-L0 = T*[N*(x0+v0*T/2+(3*F0+F1)*T^2/(24*m)-(p0+p1)/2)
                - z*(F0+F1)/2]

The prescribed angular momentum endpoint determines a line in (F1,p1), not a request to assign L1 without integrating torque. Solve the coupled line-rectangle intersection for force as close as possible to the requested force, without breaking pressure, load-rate, friction, or angular closure. Do not authorize use if this reduced domain is false or if there is no feasible solution. The initial L0 is a given postimpact state; the test makes no claim about how to compute full body strike/support impulse partition or body inertia, rotation dynamics, stability, and recovery.

Baseline is continuous force-first projection to force/friction range followed by the same angular equation for p1 but without coupling force selection to CoP rate/range. Both require the same hard guard and reject any invalid endpoint. Baseline is deliberately a decoupled method, not deployed game performance. Candidate eliminates p1 algebraically and intersects the feasible force interval. Independent reference computes cubic COM via Hermite endpoint interpolation, exact torque cubic 3/8 quadrature, clips the equality against all 4 rectangle edges, and projects requested force onto that feasible segment. The model tests whether coupling selection can recover otherwise withheld artificial solutions, not timing or broader body feasibility. Endpoint projection + affine-path convexity are the proof of pressure, friction and normal-force-slew guards; separate sampled point reconstruction only corroborates, not replaces that proof.

Training and holdout use different seeds and time-scale families, each 1,800 artificial fixtures. An internally generated witness informs a target angular increment without disclosing the witness endpoint to either solver. Intentionally impossible targets and malformed/off-domain fixtures are withheld. Loss is withheld opportunities divided by oracle-feasible count (plus force projection difference if admitted but nonoptimal). Absolute linear/angular/position/impulse/point-cone residuals and rate excess are recorded; false admission/failed reference hard-fail the evaluation. Independent oracle feasible set includes only this fixed two-point family, not all possible human movement. The queue fixes candidates and all fixture sets. No speedup claim: candidate uses one additional bounded feasibility intersection, same independent verification. Local five regression suites also check translation/reflection, zero endpoint slew, continuous input seam and ledger mutations.

Run:
    node --test pitchlab-worker/continuous-support-wrench.test.cjs
    node pitchlab-worker/run.cjs

Further work: variable height/load, independent point/shear transfer, supported impact with body/limb generalized inertia and pitch/roll/yaw, contact and release topology, continuous support feasibility across multi-step recovery. Distinguish finite force dynamics after the impact from instantaneous reaction impulses.
