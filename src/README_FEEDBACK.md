# YADPF Certification Toolbox v0.3 — online state-feedback

This is an additive extension of the validated v0.2 regional toolbox.
All v0.2 files, including the original YADPF solver, tracer, plotting,
examples and nominal/initial-cell certificate APIs, are unchanged.
New files implement a separate **online quantized feedback lookup**.

## The distinction

Version 0.2 selects a full action sequence only once, using the initial
state. Version 0.3 instead selects one action at EVERY decision stage:

    u_k = table(k, quantize(x_k))
    x_(k+1) = A*x_k + B*u_k + c

Only the observation presented to the finite policy is quantized. The plant
uses its unsnapped continuous-valued state. The resulting controller is
NOT the existing interpolated-greedy YADPF tracer: both use the same DP
reference, but can choose different actions away from DP nodes.

Thresholds are exported as the actual binary64 midpoint values; a tie goes
to the upper bin. The policy is a complete stage-by-bin table of joint
action IDs, using MATLAB/ndgrid ordering (first coordinate varies fastest).
The verifier treats sampled model coefficients, cuts, and actions as exact
rationals representing their binary64 values. It proves all initial states
in a closed initial box, not just samples of it. It does NOT prove embedded
floating-point state arithmetic or NN-to-table equivalence.

## Try it in MATLAB

Place these files beside the v0.2 files (or use the full included src).
Run one of the new examples:

    ex31_dpa_pk2d_feedback
    ex32_dpa_pkpd_feedback

Ex31 reuses Ex27 (2D PK); Ex32 reuses Ex25 (4D synthetic PK-PD). Both
generate a certified lookup, then numerically simulate it and compare its
cost with the original continuous-greedy trace. The examples are dimensionless
engineering models, not clinical controllers.

If Ex25 is already solved and traced, do **not** solve it again:

```matlab
model.A=F; model.B=G; model.cost_type='hill'; model.H=[0 0 0 1];
model.target=0.5; model.weight=1; model.terminal_weight=10; model.R=0.01;

region=[zeros(1,4); ones(1,4)/64];
opts=struct();
opts.mode='reachable';
opts.subdivisions=1;
opts.output_dir=pwd;
cert_feedback=yadpf_certify_feedback(dpf,region,model,opts);

% Numerical replay of the actual certified lookup, not the old tracer.
fb=yadpf_feedback_simulate(dpf,cert_feedback.policy,[0 0 0 0]);
disp(fb.cost)
% One online lookup at decision stage k=1:
[u,action_id,cell_id]=yadpf_feedback_policy(cert_feedback.policy,[0 0 0 0],1);

% Refine only the initial-region partition; do NOT re-solve DP:
opts.subdivisions=2;
cert_feedback16=yadpf_certify_feedback(dpf,region,model,opts);
```

To reuse a previously verified v0.2 lower-function witness, use its actual
JSON path, with the same initial region and cell ordering:

```matlab
opts.subdivisions=1; % or 2 if that is the region/partition of the old proof
opts.lower_witness=fullfile(cert_region.artifact_dir,'regional_certificate.json');
cert_feedback=yadpf_certify_feedback(dpf,region,model,opts);
```

No previously reported numerical bound is trusted: every supplied scalar
lower support is checked again exactly over the current model and cell.
The LP is not called. The same lower witness can be reused for multiple
controllers. If the lower witness is not valid on the supplied OCP/domain,
it is rejected. To use the 16-cell prior witness, the ordering must match
the v0.2 MATLAB ndgrid ordering.

An alternative complete finite lookup table can be passed via
`opts.policy`, with the same horizon, ordered admissible actions and
hard state box; the cuts need not match the DP grid. This separates
certification from the teacher. A subsequent integer NN can supply a table
of exact decisions, but bit-exact equivalence to the actual deployed
network must be established separately.

## API

`cert=yadpf_certify_feedback(dpf,region,model,opts)`; omit model or pass []
if constructed with yadpf_affine_ocp. As in v0.2, existing physical trace
provides a numerical check of callback consistency with the declared
sampled model. Its action sequence is not used in the feedback proof.

| Option | Default | Purpose |
|---|---|---|
| subdivisions | 1 | initial cells per axis (scalar or n-vector) |
| policy | [] | optional alternative table; default from dpf.U_star_matrix |
| mode | reachable | lower support domain, 'reachable' or 'box' |
| samples | 1025 | LP candidate samples per scalar term (not proof resolution) |
| lower_witness | '' | v0.2 or v0.3 per-cell lower-support JSON; recheck, no LP |
| max_cells | 256 | limit initial cells |
| max_boxes | 20000 | per-stage reachable-cell budget per initial cell |
| state_bits | 32 | outward dyadic compression of reachable state boxes |
| hill_subdivisions | 1 | rigorous Bernstein subdivision of scalar projected interval (1–32) |
| match_tol | 1e-9 | numerical callback consistency check only |
| python | YADPF_PYTHON or python | Python executable |
| output_dir | '' | existing directory for retained proof artifacts |

Outputs include certified absolute gap, policy cost upper, optimal cost
lower, minimum sampled state slack, peak/total reachable cells, separate
lower and upper verification times, per-cell lower witnesses and the full
policy. The returned policy must not be changed after certification.
Its fields are `lo, hi, cuts, N, actions, action_ids` (one-based IDs in
MATLAB). Use `yadpf_feedback_policy(policy,x,k)` at each sample.

Proof files: `ocp.mat` (unchanged v0.1 schema), `feedback.mat` (closed
initial partition, cuts, complete N×number-of-policy-nodes action table),
`feedback_certificate.json` (model and policy file hashes, per-cell
verified lower witnesses, diagnostics and directed numerical bounds).
Recheck without the LP:

    python yadpf_certify_feedback.py --mat /path/ocp.mat --feedback /path/feedback.mat --verify-witness /path/feedback_certificate.json --json recheck.json

For a singleton initial region the checker performs exact rational
closed-loop lookup replay, including exact threshold comparisons and
total trajectory cost; it does not use box hull merging.

## Proof in brief

1. Obtain the exact verified affine Bellman subsolution
   B_k(x)=p_k^T x+c_k. This is independent of the policy, and valid on
   all feasible trajectories from the whole initial cell. (See v0.2.)
   At stage k, write the sum of affine scalar state-cost minorants as
   s_k(x). Define d(u)=B*u+c, q(u)=input_cost(u)+p_(k+1)^T d(u).
   The exact lower recursion gives

       B_k(x) = s_k(x) + p_(k+1)^T A*x + c_(k+1) + min_u q(u).

   Every feasible feedback path obeys

       J_policy(x0)-B_0(x0)
         = sum_{k=0}^{N-1} [g_k(x_k)-s_k(x_k)+q(u_k)-min_u q(u)]
           + [Phi(x_N)-B_N(x_N)].

2. For each initial cell, intersect its enclosing box with every possible
   quantizer cell, using threshold splitting. At each stage the lookup
   supplies a unique joint action on each nonempty piece. Map the entire
   piece via exact signed affine box projection. If the resulting enclosure
   crosses the hard sampled box, the verifier is **inconclusive** and
   emits no certificate. This is not necessarily a real counterexample.
   Once exact inclusion is proved, round the enclosure outward to dyadic
   numbers and intersect with the known hard box. This does not clip or
   change the modeled physical state.

3. Intersect each successor enclosure with all applicable next quantizer
   cells. When different branches enter the same cell, merge with the
   componentwise hull of all their boxes and the maximum of their
   accumulated upper cost and residual bounds. Thus every reachable
   trajectory continues to be covered, with possible overapproximation.
   For numerical enclosure purposes, left-cell closures also cover limits
   at a threshold; an exact singleton at a threshold belongs only to the
   upper bin.

4. The quadratic scalar residual is convex, so its maximum is at endpoints.
   For a Hill term, write its residual as P(z)/(1+z^3)^2 on z>=0.
   Express P and the denominator in the same-degree Bernstein basis on
   the full scalar interval. All denominator coefficients are positive.
   The ratio is a convex combination of coefficient ratios, so the
   largest ratio is a rigorous upper bound on the interval. It may be
   tightened by subdividing the interval. No sampled maximum or floating
   optimizer is accepted as proof. All bounds and arithmetic in this
   procedure are exact rational or outward dyadic.

5. Accumulate and maximize the residual bounds on all branches, including
   the terminal residual. Intersect with the independent upper-minus-lower
   bound (valid over each initial cell) and the policy cost upper
   (all supported costs are nonnegative). Take the maximum of the cell
   gaps. In general the gap is not the difference of regional cost extrema.

This method avoids an exhaustive tensor *verification* grid over the full
plant domain at every stage but does use a finite policy table and reachable
quantizer cells. Many cells/merges may be needed for a wide region or long
horizon. Initial-cell refinement can improve the bound but is not claimed
to be monotonically tighter in general.

## Independent development results (before MATLAB runtime validation)

All fixtures reconstruct the node-action table using a separate Python DP
implementation and the previous sampled benchmark coefficients. They are
NOT newly exported MATLAB action tables. The numerical table-generation
step is not trusted in the proof; the verifier certifies the exact table
actually supplied. Therefore MATLAB results may differ.

| Case / closed initial box | Initial cells | Certified absolute gap upper | Peak reachable boxes |
|---|---:|---:|---:|
| 2D PK, [0,1/64]^2 | 1 | 0.001777606105 | 1 |
| 4D PK-PD, [0,1/64]^4 | 1 | 0.018988899662 | 2 |
| 4D PK-PD, same box | 16 | 0.014652407305 | 2 |
| Signed affine, x0 ± 1/32 | 1 | 0.059746945045 | 6 |

The 4D 1-cell computation reused the prior regional lower witness and
reported ~0.12 s lower recheck + ~0.11 s upper verification. The 16-cell
experiment recomputed lower witnesses and took ~9.9 s total. Timing is
environment dependent. The exact nominal 4D lookup cost from rest is
1.105583381492 (rounded upward), higher than the old continuous-state
greedy reference 1.099160010598: this is a different policy, as expected.
The exact nominal gap upper against the reused nominal lower function is
0.008308035947. Sampled feasibility was proved on the stated regions.

Tests:

    python test_yadpf_certify.py
    python test_benchmark_regressions.py
    python test_regional_certify.py
    python test_feedback_certify.py

Regression checks on all old tools pass. New tests verify exact right-tie
selection, feedback action changes, exact finite-action exhaustive optimum
comparisons at rational initial states, independent reuse for a different
policy, active sampled-box feasibility and rejection, exact rational Hill
upper bounds, invalid IDs/cuts, resource limit failures, tampered witness
and file rejection, and saved benchmark witness rechecks. The small toy
model exercises a genuinely active state constraint. These tests are not
a formal proof of software correctness.

MATLAB and Octave were unavailable in the development environment;
Ex31/Ex32 require execution on the user's machine. No clinical,
continuous-time ODE/intersample, uncertain-plant, arbitrary callback,
integer neural inference equivalence, or MCU arithmetic certificate is
claimed. Next: exchange actual MATLAB proof artifacts, test the active
constraint on the main synthetic PK-PD example and compare tuned P/PI
before training a network.
