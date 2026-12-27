% Regional certificate of a fixed-sequence policy for the synthetic PK-PD OCP.
% This is a normalized mathematical benchmark, not a patient/controller model.
% Existing ex25 still uses exactly the same solver/tracer.
ex25_dpa_pkpd
model.A=F;model.B=G;model.cost_type='hill';model.H=[0 0 0 1];
model.target=0.5;model.weight=1;model.terminal_weight=10;model.R=0.01;

% Small closed region near rest, dyadic width. Certify the existing
% ex25 sequence throughout the entire box (not greedy feedback).
region=[zeros(1,4); ones(1,4)/64];
opts.source='existing';
opts.mode='reachable';
opts.subdivisions=1;
opts.output_dir=pwd;
cert_region=yadpf_certify_region(dpf,region,model,opts);

% To construct an initial-cell sequence atlas instead, uncomment:
% opts.source='centers';
% opts.subdivisions=2; % 2^4 initial cells, 16 tracer calls (no new DP solve)
% cert_atlas=yadpf_certify_region(dpf,region,model,opts);
