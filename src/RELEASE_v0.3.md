# YADPF Certification Toolbox v0.3 — frozen online feedback release

This release is an additive merge of the corrected v0.3 feedback extension
onto the user's frozen v0.2 `src(4).zip` snapshot. All 79 original non-cache
files are preserved byte-for-byte (including the user's fishery example,
solver, tracer, plotting and `.gitignore`). Generated Python caches are not
included. No scheduled PK–PD, affine-history research, or neural-training
pilots are included in this core release.

## Public APIs

- `yadpf_certify.m`: nominal sequence certificate (v0.1).
- `yadpf_certify_region.m`: initial-cell sequence policy certificate (v0.2).
- `yadpf_certify_feedback.m`: quantized online feedback policy certificate (v0.3).
- `yadpf_feedback_table.m`, `yadpf_feedback_policy.m`,
  `yadpf_feedback_simulate.m`: export, evaluate and simulate that policy.

Read `README_FEEDBACK.md`, run `ex31_dpa_pk2d_feedback` or
`ex32_dpa_pkpd_feedback` in MATLAB. The corrected MATLAB wrapper includes
escaped newline sequences in the error and reporting strings that previously
caused a character-vector termination error. Python dependencies are the
unchanged `requirements.txt`.

## Regression verification of the merged release

Run from `src`:

```bash
python test_yadpf_certify.py
python test_benchmark_regressions.py
python test_regional_certify.py
python test_feedback_certify.py
```

All 22 Python unit tests and both preceding nominal benchmark regressions
passed on the merged release; see `test_results_frozen_v03.txt`. The feedback
suite rechecked the bundled saved certificates. The previous corrected
MATLAB implementation was run successfully by the user on the 4-D benchmark;
MATLAB/Octave is not available in this execution environment, so the merged
MATLAB scripts were not executed here. The wrapper is the same corrected
source from the previous feedback fix.

Scope: exact declared affine sampled model with supported costs and finite
admissible actions, hard sampled-box feasibility and regional optimality gap
for the actual exported finite online lookup. No proof for arbitrary callbacks,
ODE/intersample behavior, uncertified regions, neural policies, or MCU arithmetic.

The scheduled-reference, tighter affine-history reachability, and integer NN
experiments remain separate research pilots until their interfaces and supported
model classes are consolidated into a subsequent release.
