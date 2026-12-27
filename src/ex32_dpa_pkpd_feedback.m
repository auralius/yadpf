% Regional ONLINE feedback: normalized engineering 4D PK-PD example.
% No clinical or dosing claims.
ex25_dpa_pkpd
model.A=F;model.B=G;model.cost_type='hill';model.H=[0 0 0 1];
model.target=0.5;model.weight=1;model.terminal_weight=10;model.R=0.01;
region=[zeros(1,4);ones(1,4)/64];
opts=struct();opts.output_dir=pwd;
% To reuse the v0.2 lower proof for the same initial region:
% opts.lower_witness='path/to/regional_certificate.json';
cert_feedback=yadpf_certify_feedback(dpf,region,model,opts);
fb=yadpf_feedback_simulate(dpf,cert_feedback.policy,x0);
fprintf('Nominal online lookup cost : %.12f (numerical replay)\n',fb.cost);
fprintf('Continuous greedy cost     : %.12f\n',dpf.trace_cost);
figure;
stairs(fb.t,[fb.u fb.u(:,end)],'LineWidth',1.4);hold on
stairs(dpf.t_star,dpf.u_star{1},'--','LineWidth',1.2);
xlabel('Normalized time');ylabel('u');legend('Quantized online lookup','Continuous greedy');
grid on;
