# YADPF Certification Toolbox v0.2 — regional extension

This release is based on the user's cleaned `src(2).zip` (v0.1 baseline).
The MATLAB solver, tracer, plotting functions, original examples, and nominal
certificate wrapper are unchanged. In the Python nominal backend, only the
initial-condition box argument was generalized; all old tests pass. Regional
verification is implemented separately. See README.md for the nominal API.

## What is certified?

Let C be a closed initial-state rectangle inside the declared hard sampled
state box, and let C_i be a Cartesian partition of C. At the initial sample,
select one fixed finite-action sequence u_i for a cell containing x0, then
apply that sequence using ZOH at each control stage. At shared boundaries,
any incident cell's certified sequence is valid; the MATLAB lookup chooses
the first matching cell.

This is an **initial-state-dependent open-loop sequence policy**, not an
online feedback controller, a proof of the interpolated greedy DP policy,
or a neural-network certificate. It is a first regional verification
benchmark and potentially a simple policy representation in its own right.
Sequences may be selected by YADPF tracing at cell centers. Correctness does
not depend on the sequences being optimal; any legal sequence that is
feasible for *every* initial state in its cell is acceptable.

The verifier proves, for every x0 in C,

    sampled state constraints hold for the selected sequence
    0 <= J_sequence(x0) - J_star(x0) <= epsilon_C

where J_star is the constrained optimum of the explicitly declared sampled
finite-action OCP for that initial state. No fixed relative gap is claimed.
A large upper gap is valid but may be uninformative.

## Run the first example in MATLAB

Unpack the full source archive, place src on the MATLAB path, and run:

    ex29_dpa_pkpd_region

This runs existing ex25 and certifies its already traced action sequence
for every x0 in [0,1/64]^4. With the previous user-supplied actual MATLAB export,
the expected uniform absolute gap is <= 0.009279778307. The original nominal
gap from rest was <= 0.001884665054. The 4-D model is a normalized engineering
benchmark, not a clinical model.

If ex25 is already solved and traced, append these commands instead:

```matlab
model.A=F; model.B=G;
model.cost_type='hill';
model.H=[0 0 0 1];
model.target=0.5;
model.weight=1;
model.terminal_weight=10;
model.R=0.01;

region=[zeros(1,4);ones(1,4)/64];  % row 1 = lower, row 2 = upper

opts=struct();
opts.source='existing';           % reuse actual x0=0 trace; one cell
opts.subdivisions=1;
opts.mode='reachable';
opts.output_dir=pwd;              % optional; omit to avoid proof directories

cert_region=yadpf_certify_region(dpf,region,model,opts);
```

The second example, `ex30_dpa_affine_region`, runs existing ex28 (signed
affine dynamics, two inputs, non-diagonal quadratic costs) and constructs
four initial cells around its original x0. It traces one sequence per center
without resolving DP. The exact regional proof is independent of the grid.

For a new initial-cell atlas with the 4-D benchmark, set:

```matlab
opts.source='centers';
opts.subdivisions=2;             % 2^4 = 16 initial cells
cert_atlas=yadpf_certify_region(dpf,region,model,opts);
[U,cell_id]=yadpf_region_policy(cert_atlas,[0.002 0.004 0.006 0.008]);
% U has N rows and m columns. Select ONCE and apply row k at stage k.
```

The atlas succeeds only if all representative sequences are feasible for
all initial states of their respective closed cells. It is not guaranteed
that a center trace is feasible over the entire cell; if any fails, the
function rejects the complete regional certificate. Try a smaller region,
finer subdivision or different feasible sequences; the verifier does not
silently skip failed cells.

## API and proof artifacts

`cert=yadpf_certify_region(dpf,region,model,opts)`. For problems created
with `yadpf_affine_ocp`, omit model or pass [].

| Option | Default | Meaning |
|---|---|---|
| source | centers | trace centers, or 'existing' for one cell and previous physical trace |
| subdivisions | 1 | scalar or n-vector number of initial cells per axis |
| max_cells | 256 | limit on number of initial cells (not verification grid nodes) |
| mode | reachable | 'reachable' or 'box' lower subsolution domain |
| samples | 1025 | candidate LP samples per scalar term, not proof resolution |
| python | YADPF_PYTHON or python | executable in active Python environment |
| output_dir | '' | set to existing directory to preserve new unique proof directory |
| match_tol | 1e-9 | numerical representative callback consistency check only |

The returned fields include:
* `gap_upper`, `gap_decimal`: pointwise uniform upper on the optimality gap.
* `lower_bound`: a lower bound on the minimum optimal cost anywhere in C.
* `upper_bound`: an upper bound on the maximum selected sequence cost in C.
* `min_sampled_slack`: lower bound on the smallest distance to a hard sampled state-box face, over the entire region/horizon.
* `cells`: per-cell witnesses, bound numbers and proof diagnostics.
* `policy`: complete cell endpoints and sequence tensor. Do not edit policy data after certification.
* `artifact_dir`: directory containing export files and JSON, if retained.

The regional gap **is not computed as upper_bound minus lower_bound**:
those extrema may occur at entirely different initial states. We bound the
cost-minus-affine-lower-function at the *same* initial state.

MATLAB checks each representative physical trace against the declared
sampled map and stage/terminal callbacks numerically. As in v0.1, arbitrary
callback equality over the rest of the domain is not proved. Prefer the
declarative model constructor for new OCPs. The exported binary64
coefficients/actions/box bounds are interpreted as exact rational numbers.
Input sampling/action grids are not changed; optional initial-cell splitting
creates more representative action sequences, not a new DP value grid.

Proof files (if retained):
* ocp.mat (v0.1 base model schema)
* region.mat (schema_version=1; region_lo, region_hi; cell_lo/cell_hi each
  C×n; traces N×m×C; every sequence must use original complete finite actions)
* regional_certificate.json (per-cell exact rational lower and upper proof
  witnesses, directed bounds, hashes of both MAT files).

Recheck an actual MATLAB regional proof without the LP:

    python yadpf_certify_region.py --mat /path/ocp.mat --region /path/region.mat --json rechecked.json --verify-witness /path/regional_certificate.json

The checker verifies both file hashes, tiling coverage and every lower and
upper witness independently, recomputing the exact bounds. It ignores the
prior reported bound numbers. This is not a cryptographic signature or
formal audit of code. Save outputs to a fresh path.

## Proof construction

### 1. Reachable lower functions on all initial states

For each cell propagate a box enclosing **all feasible trajectories**
from that cell, using exact signed affine interval ranges over the full
joint action set and intersection with the hard state box. Round propagated
intervals outward to dyadic numbers. The lower-support domain is therefore
not a tube around the selected trajectory.

As in v0.1, build time-varying affine lower supports on every relevant
scalar projection. The LP proposes slopes at the exact cell midpoint.
Each quadratic/Hill support is independently proved over its full scalar
interval, not just at the LP sample locations. Sum the supports and use
exact Bellman recursion over all original actions. This yields

    B_i(x)=p_i^T x + c_i <= J_star(x)  for all x in C_i.

All supported stage/terminal costs are nonnegative, hence max(0,B_i(x)) is
also a valid lower bound. The initial box can be a singleton; v0.1 nominal
calls retain identical behavior.

### 2. Exact feasible upper policy on a cell

With the selected sequence fixed, preserve correlation with x0:

    x_k = M_k x0 + v_k
    M_0=I, v_0=0
    M_(k+1)=A M_k
    v_(k+1)=A v_k + B u_k + c.

Each sampled state coordinate is affine in x0. Its exact extrema over a
rectangle are obtained by choosing the appropriate endpoint according to
each coefficient's sign. For each k, every coordinate range must lie inside
the hard state box. The verifier rejects a failing cell even if its center
trajectory is feasible.

### 3. Same-state regional gap

For the pure quadratic PSD cost, the cost of the fixed sequence is a
convex quadratic in x0. Subtracting B_i leaves a convex quadratic.
For cells with at most 10 varying axes, exact evaluation at all distinct
box vertices yields the exact maximum of that difference. This is a
mathematical vertex argument, not an arbitrary point-sampling approximation.

For a Hill objective (or higher-dimensional quadratic box), every scalar
projection along the fixed sequence is affine in x0. Construct a scalar
affine majorant on its exact projected interval (Hill intervals are first
rounded outward to dyadics). Quadratics use an exact secant. Hill candidates
use a numerical secant slope and sampled intercept, but acceptance requires
exact rational Bernstein nonnegativity of the reversed polynomial inequality
on the whole interval. If needed, increase the intercept or use a sound
constant endpoint maximum, since the Hill output is monotone on z>=0 and
squared error is convex in output. Summing the proved scalar majorants
yields an affine majorant U_i(x) to the entire sequence cost. Input costs
are evaluated exactly. Maximize U_i-B_i by exact box projection. Intersect
the resulting upper gap with the upper sequence cost (valid because
J_star >= 0). All proofs are checked again from their witnesses.

    epsilon_i >= max_{x in C_i} (J_sequence_i(x)-J_star(x))
    epsilon_C = max_i epsilon_i

Exact tiling validation rejects missing cells, duplicate cells/interior
overlaps, noncontiguous axes, and cells outside the declared rectangle.
Thus every initial condition is covered, including boundaries.

## Numerical validation

The old nominal regression tests still reproduce both 2-D/4-D result bounds.

Using the previous **actual MATLAB-exported** ex25 sequence from rest, the
fixed-sequence regional proof was rerun for three closed boxes. The lower
supports and upper majorants cover continuous states within these boxes:

| Initial box | Verified upper on uniform gap | Upper sequence cost |
|---|---:|---:|
| [0,1/64]^4 | 0.009279778307 | 1.099209512787 |
| [0,1/16]^4 | 0.034078457180 | 1.100035643963 |
| [0,1/8]^4  | 0.075034834987 | 1.103035806587 |

All three had minimum sampled-box slack zero (the region includes rest,
which lies on the lower bound). No sampled violation occurred over any
of the three complete boxes. These are absolute bounds, not relative to
a varying optimum. Wider regions predictably increase conservatism;
these results do not establish a small uniform gap on the entire [0,2]^4
state space or demonstrate DP superiority over PI.

Bundled fixtures: `benchmarks/pk4d_region.mat` uses the independent v0.1
Python PK–PD reconstruction and the corresponding sequence, which reproduces
the actual MATLAB regional result above. `benchmarks/affine_region_model.mat`
and `benchmarks/affine_region.mat` form a four-cell signed quadratic atlas
with exact exhaustive-optimal representative sequences: uniform gap
0.044981944666, regional lower bound 0.410282236232, regional policy upper
0.486184090376, minimum sampled slack 0.408935546875. These are independently
generated fixtures, not the MATLAB wrapper's run.

    python test_yadpf_certify.py
    python test_benchmark_regressions.py
    python test_regional_certify.py

    python yadpf_certify_region.py --mat benchmarks/pk4d.mat --region benchmarks/pk4d_region.mat --json new_pk4d.json
    python yadpf_certify_region.py --mat benchmarks/affine_region_model.mat --region benchmarks/affine_region.mat --json new_affine.json

All 8 old nominal tests, both old benchmark regressions, 6 new regional
tests, and both independent saved regional witness rechecks passed.
The regional tests also compare exact enumerated finite-action optima at
multiple continuous-state points, reject a center-feasible but regionally
infeasible sequence, reject missing or overlapping partitions, reject a
tampered upper witness, and cover singleton dimensions/MAT import.
MATLAB was unavailable in the development environment; the new MATLAB
wrapper and examples require their first runtime test on the user's machine.

## Next step / limitations

The certifiable policy is not currently a state-feedback policy. Once
initial cell is selected, subsequent deviations/measurement errors
are not part of this deterministic sampled-model certificate. No claims
about floating-point MCU execution, ODE accuracy, intersample constraints,
plant/model uncertainty, non-box or hard terminal equality constraints,
general nonlinear dynamics, or neural policies are made. The natural
next extension is a quantized state-feedback policy whose decisions can
be enumerated and rigorously enclosed across each state cell at every
stage. Keep that separate from the initial-cell certificate.
