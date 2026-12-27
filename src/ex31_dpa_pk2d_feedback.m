% Regional ONLINE feedback (not initial-cell fixed sequence): synthetic 2D PK.
ex27_dpa_pk2d_interp
model.A=A;model.B=G;model.cost_type='quadratic';
model.Q=diag([0 1]);model.Qf=diag([0 qf]);model.R=r;model.x_ref=[0;1];
region=[zeros(1,2);ones(1,2)/64];
opts=struct();opts.output_dir=pwd;
cert_feedback=yadpf_certify_feedback(dpf,region,model,opts);
fb=yadpf_feedback_simulate(dpf,cert_feedback.policy,x0);
fprintf('Nominal online lookup cost : %.12f (numerical replay)\n',fb.cost);
fprintf('Continuous greedy cost     : %.12f\n',dpf.trace_cost);
