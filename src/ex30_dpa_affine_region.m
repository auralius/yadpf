% Regional quadratic verification with signed dynamics and two inputs.
% Reuse ex28 and its solution without modifying solver/tracer.
ex28_dpa_affine_cert
region=[x0-1/32;x0+1/32];
opts=struct();
opts.subdivisions=2;
opts.source='centers';
opts.output_dir=pwd;
cert_region=yadpf_certify_region(dpf,region,model,opts);
% Select once at the actual initial state, then apply N ZOH actions:
[U,cell_id]=yadpf_region_policy(cert_region,x0);
disp(U)
fprintf('Selected initial cell: %d\n',cell_id);
