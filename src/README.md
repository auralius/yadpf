# YADPF Certification Toolbox v0.1

> **v0.2 regional extension:** See [README_REGIONAL.md](README_REGIONAL.md) for the new initial-cell sequence certificate. The original nominal v0.1 API below remains supported.

A reusable, independent **nominal optimality-gap verifier** for a supported class of
finite-horizon sampled OCPs. This release generalizes the grid-free affine
Bellman subsolution used in the previous 2-D and 4-D certification experiments.
It does not modify or replace `yadpf_solve.m` or `yadpf_trace.m`.
No neural-network, patient, or clinical application is claimed.

## Install and quick start

Copy the four MATLAB/Python implementation files into the same directory on
your MATLAB path (e.g. YADPF's `src`):

* `yadpf_certify.m`
* `yadpf_certify.py`
* `yadpf_cert_model.m`
* `yadpf_affine_ocp.m`

Use your existing ZOH version of YADPF, with the physical trace fields
`x_star`, `u_star_unsimulated`, and preferably `trace_stage_cost`.
Activate the Python environment that has NumPy and SciPy:

    conda activate cv51-py314
    python -c "import numpy, scipy; print(numpy.__version__, scipy.__version__)"

If MATLAB does not inherit that environment, set `opts.python` to the absolute
path returned by `which python` in the activated environment, or set the
`YADPF_PYTHON` environment variable. No Python-MATLAB engine is required:
MATLAB writes a v7 MAT file, runs the verifier as a separate process, and
reads its JSON result. The Python tool was tested with NumPy 2.3.5 and SciPy
1.17.0, and uses standard Python Fraction arithmetic for proof.

### Existing PK–PD example (ex25)

Keep the existing callbacks, solver and tracer. After
`dpf = yadpf_trace(dpf,x0);`, add:

```matlab
model.A = F;
model.B = G;
model.cost_type = 'hill';
model.H = [0 0 0 1];
model.target = 0.5;
model.weight = 1;
model.terminal_weight = 10;
model.R = 0.01;

opts.mode = 'both';
opts.output_dir = pwd;  % optional: retain ocp.mat and certificate.json
cert = yadpf_certify(dpf,x0,model,opts);
```

For the existing unit-sampled 40-stage example with 11 actions this declares
exactly the previously certified sampled-model Hill objective. Expected
reachable-mode bounds (previous MATLAB export and independent Python reconstruction):

    Certified lower bound  : 1.097275345544
    Certified upper bound  : 1.099160010598
    Maximum optimality gap : 0.001884665054

### Existing 2-D example (ex27)

After tracing, add:

```matlab
model.A = A;
model.B = G;
model.cost_type = 'quadratic';
model.Q = diag([0 1]);
model.Qf = diag([0 8]);
model.R = 1/64;
model.x_ref = [0;1];
cert = yadpf_certify(dpf,x0,model);
```

Expected reachable gap upper: 0.001258094686.

### A new OCP (recommended declarative workflow)

For newly defined affine problems avoid duplicating your callbacks; build them
directly from the same model passed to the verifier:

```matlab
dpf.states = {linspace(-1,1,33),linspace(-1,1,33)};
dpf.inputs = {[-1 0 1],[-0.5 0.5]};
dpf.T_ocp = 1;
dpf.T_dyn = 1;
dpf.n_horizon = 4;

model.A = [0.5 -0.25; 0.125 0.5];
model.B = [0.25 -0.125; 0 0.25];
model.c = [0.125; -0.0625];
model.cost_type = 'quadratic';
model.Q = [1 0.5; 0.5 1];
model.Qf = [2 -1; -1 2];
model.R = [0.125 0.0625; 0.0625 0.25];
model.x_ref = [0.5; -0.25];
model.u_ref = [0; 0.25];

x0 = [0.25 -0.125];
dpf = yadpf_affine_ocp(dpf,model);  % sets standard callbacks and dpf.cert_model
dpf = yadpf_solve(dpf,'linear');
dpf = yadpf_trace(dpf,x0);
cert = yadpf_certify(dpf,x0);
```

The new example `ex28_dpa_affine_cert.m` includes an exhaustive numerical
check across all 216 possible action sequences. The Python test suite verifies
this problem using exact rational arithmetic independently of MATLAB.

## Supported OCP class

Minimize sum of discrete stage costs plus terminal cost, subject to
`x[k+1] = A*x[k] + B*u[k] + c`, the finite original joint action set, and
sampled hard box bounds (extrema of each `dpf.states` grid). The horizon is
`N=dpf.n_horizon-1`. There is no tensor verification grid.

* Time-invariant affine sampled dynamics of arbitrary finite dimension, with
  signed coefficients, multiple inputs, and affine drift.
* Joint action set = Cartesian product of the complete original input grids.
  Python API also accepts an explicit finite list of joint action vectors.
* Quadratic stage cost
  `(x-x_ref)'*Q*(x-x_ref) + (u-u_ref)'*R*(u-u_ref)`,
  terminal `(x-x_ref)'*Qf*(x-x_ref)`. Q, Qf, R may be non-diagonal but must
  be exactly symmetric positive semidefinite. General PSD matrices are
  decomposed into weighted squares of linear projections by exact rational
  elimination (zero pivots are handled, negative pivots rejected).
* Supported Hill cost:
  `weight*(z^3/(1+z^3)-target)^2 + (u-u_ref)'*R*(u-u_ref)`, z=H*x,
  terminal `terminal_weight*(z^3/(1+z^3)-target)^2`.
  The projection H*x must be nonnegative on the entire hard box; target in
  [0,1], weights >=0. This is a mathematical test function, not a clinical
  dosing model.
* State and input references and c default to zero. Hill target defaults
  to 0.5, stage weight to 1, terminal weight to 10.

The coefficients and costs are **already discrete over T_ocp**; do not multiply
by T_ocp again in the verifier. If your stage callback multiplies by dt, include
that factor in Q, R or weight. Terminal costs are not multiplied by dt.

The optional constructor requires T_dyn=T_ocp. For a preexisting callback with
T_dyn<T_ocp, you may use the wrapper with A,B,c representing the *entire*
T_ocp map and the actual discrete stage cost. It checks the physical trace at
the OCP sampling instants; it does not certify the composition of substeps or
the continuous-time model. Exact or approximate discretization/modeling is the
user's responsibility.

Specifically **not** supported: arbitrary nonlinear state-update callbacks
(e.g. fishery), time-varying models/costs, arbitrary nonlinear costs, arbitrary
state/input coupling or non-box constraints, hard terminal equality
constraints, continuous input sets, FOH, inexact PSD matrix acceptance,
uncertain dynamics, or a regional/unit-wide policy gap. Unsupported model
fields or costs are rejected rather than ignored. Multilinear nonlinear
verification is a future backend.

## MATLAB options and outputs

`cert = yadpf_certify(dpf,x0,model,opts)`

| Option | Default | Meaning |
|---|---|---|
| mode | reachable | 'box', 'reachable', or 'both'; best certified lower bound returned |
| samples | 1025 | Numerical LP candidate samples per scalar term per stage; not proof resolution |
| python | YADPF_PYTHON or python | Python executable (not a shell command) |
| output_dir | '' | If set to an existing directory, retain a unique run folder containing MAT and JSON |
| match_tol | 1e-9 | Relative/absolute numerical nominal callback consistency check, not proof tolerance |

Main result fields: `cert.lower_bound`, `cert.upper_bound`, `cert.gap_upper`,
`cert.relative_gap_pct` (undefined for zero upper cost), `cert.runtime`,
`cert.best`, `cert.results`, `cert.artifact_dir`, `cert.certified`.
The numeric bounds are directionally rounded binary64; the corresponding
12-decimal strings are independently rounded in the rigorous direction.
The gap is computed from exact rational bounds, not by subtracting the rounded
displayed numbers. Runtime is the chosen lower proof's time including candidate
LP and support verification, excluding MATLAB solve/trace, export, process
startup, and replay. 'both' runs two independent passes. A large certified gap
is still a valid bound; it does not mean the feasible control is near optimal.

If the declared model differs numerically from the recorded nominal states or
stage/terminal costs, the MATLAB wrapper rejects it. This detects many common
mistakes, but does not prove equality of arbitrary callbacks elsewhere. The
mathematical claim is **only about the explicitly declared model**. Use
`yadpf_affine_ocp` for new examples to eliminate separate callback definitions.

## Proof in brief

For each time k, decompose the state cost into scalar nonnegative terms
w*f(h'*x). Establish affine lower supports a*(h'*x)+b on projection intervals
covering all feasible states at that stage. Sum supports to obtain
`q_k'*x + beta_k <= state_cost_k(x)`.

For a signed affine map, interval propagation uses the exact extrema of each
signed row of A over the current enclosing box and the exact minimum/maximum
of each row of B*u over all original joint actions, plus c. Round each next
box outward to dyadics and intersect with the hard box. Because this covers
every feasible trajectory from the nominal x0, we need not cover just the
reference trajectory and we must not shrink to the reference trajectory.
For 'box' mode use the full hard box at every stage.

For the terminal affine lower function, p_N=q_N, d_N=beta_N. Then for k=N-1,...,0:

    p_k = q_k + A' * p_(k+1)
    d_k = beta_k + d_(k+1) + p_(k+1)'*c
          + min_{u in U} [input_cost(u) + p_(k+1)'*B*u]

The exact finite-action minimum and proved supports yield the Bellman
subsolution inequality for every feasible transition. Telescoping along
any feasible trajectory gives `p_0'*x0 + d_0 <= J*(x0)`.
Because all supported objectives are nonnegative, zero is also a valid bound.

The LP proposes the support slopes using finite samples. Its objective is NOT
a certified lower bound. Quadratic supports are re-minimized exactly over
their scalar interval; Hill supports are verified by exact rational Bernstein
polynomial bounds with subdivision. If a support cannot be proved, the
generator decreases its intercept or uses a provably nonpositive affine
fallback. A failed numerical LP can fall back to zero slopes. Neither
candidate failure nor proof inconclusiveness is accepted as proof.
The proof pass reconstructs and verifies every support again independently of
the LP and then computes the exact rational recursion. Exact replay of the
chosen sequence, checking the sampled hard box and each original action,
gives a feasible upper bound. If replay is infeasible, fail without issuing
a certificate; the finite penalty used by YADPF is not a feasibility proof.

## Standalone Python / saved certificate witnesses

With `opts.output_dir` specified, each run makes a unique folder. Its MAT file
contains the full model and original action sequence; its JSON stores exact
rational affine support pairs, proof metadata, directed bounds, and a SHA-256
identifier of that MAT file. To independently recompute the certificate from
the witness without running a numerical LP:

    python yadpf_certify.py --mat /path/to/ocp.mat --json rechecked.json --verify-witness /path/to/certificate.json

The verifier checks the file hash, re-proves the supports, repeats exact
Bellman recursion and exact feasible replay, and ignores the originally
reported bound numbers. Use a fresh JSON output path; existing outputs are
not overwritten. This is a mathematical proof witness and checker, not a
signature, security guarantee, or formal audit of the implementation.

For direct Python use, `make_model(A,B,lo,hi,actions,x0,trace,R,...)` accepts
arrays of dimension n×n, n×m, K×m actions and N×m trace. Each row is one
joint input. Import `certify`, `replay`, `verify_supports`, `result_row`.
A model can also be read with `from_mat`. For a direct MAT export, fields
are schema_version=1, A, B, c, lo, hi, actions, x0, trace, N, R, u_ref,
cost_type, and Q,Qf,x_ref for quadratic or H,target,weight,terminal_weight
for Hill. All coefficients are interpreted as exact rationals of their
binary64 representations.

## Reproducible tests

Run these commands from this toolbox directory:

    python test_yadpf_certify.py
    python test_benchmark_regressions.py

Or just verify the bundled independent benchmark fixtures:

    python yadpf_certify.py --mat benchmarks/pk2d.mat --json pk2d_new.json --mode both --samples 1025
    python yadpf_certify.py --mat benchmarks/pk4d.mat --json pk4d_new.json --mode both --samples 1025

The small MAT fixtures are reconstructed independently in Python using the
previous V2 benchmark reconstruction (17² and 21⁴ interpolated DP).
They are **not** the user's actual MATLAB exports. The resulting numbers
match the prior user-reported MATLAB logs to the precision shown.

| Case | Verified lower (reachable) | Feasible upper | Gap upper |
|---|---:|---:|---:|
| 2-D quadratic | 3.338442239063 | 3.339700333749 | 0.001258094686 |
| 4-D Hill | 1.097275345544 | 1.099160010598 | 0.001884665054 |

The test suite also checks all feasible sequences for signed dynamics with
two inputs and non-diagonal costs (216 sequences), a sampled active-box
problem (17 feasible of 27 sequences), a changed Hill cost (27 sequences),
zero costs, exact PSD factorization, invalid-model and tampered-witness
rejection, and single-state/single-input MAT import. All Python tests passed.
MATLAB/Octave was unavailable in the development environment; the MATLAB
wrapper, constructor and new example were reviewed against current source
but require their first runtime test on your MATLAB installation.

**Scope:** the certificate bounds the nominal optimum of the exported
mathematical sampled finite-action OCP. It does not prove a guarantee for
the original continuous-time ODE, intersample constraints, actual numerical
execution, plant uncertainty, a uniform initial-state region, or a neural
feedback policy. Tightness depends on the affine subsolution class and
candidate selection; the toolbox does not guarantee a requested gap.
