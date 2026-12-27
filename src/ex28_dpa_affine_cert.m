% New non-PK regression/demo for YADPF Certification Toolbox v0.1.
% Signed dynamics, affine drift, two inputs, full quadratic cost matrices.
% Place this directory and your existing YADPF src on the MATLAB path.
clear
clc

dpf.states = {linspace(-1,1,33),linspace(-1,1,33)};
dpf.inputs = {[-1 0 1],[-0.5 0.5]};
dpf.T_ocp = 1;
dpf.T_dyn = 1;
dpf.n_horizon = 4;                         % three decisions
x0 = [0.25 -0.125];

model.A = [0.5 -0.25; 0.125 0.5];
model.B = [0.25 -0.125; 0 0.25];
model.c = [0.125; -0.0625];
model.cost_type = 'quadratic';
model.Q = [1 0.5; 0.5 1];
model.Qf = [2 -1; -1 2];
model.R = [0.125 0.0625; 0.0625 0.25];
model.x_ref = [0.5; -0.25];
model.u_ref = [0; 0.25];

% The constructor creates the usual callbacks directly from model.
dpf = yadpf_affine_ocp(dpf,model);
dpf = yadpf_solve(dpf,'linear');
dpf = yadpf_trace(dpf,x0);
opts.mode = 'both';
opts.output_dir = pwd;                    % retain MAT export + witness JSON
% opts.python = '/path/to/conda/env/bin/python'; % optional
cert = yadpf_certify(dpf,x0,[],opts);
disp(cert.best)

% Independent small OCP exhaustive comparison, a numerical sanity check.
[u1,u2]=ndgrid(dpf.inputs{:});
actions=[u1(:) u2(:)];
Jbest=inf;
for i=1:size(actions,1)
    for j=1:size(actions,1)
        for k=1:size(actions,1)
            seq=actions([i j k],:);
            x=x0(:); J=0; feasible=true;
            for s=1:3
                u=seq(s,:).'; dx=x-model.x_ref; du=u-model.u_ref;
                J=J+dx.'*model.Q*dx+du.'*model.R*du;
                x=model.A*x+model.B*u+model.c;
                feasible=feasible && all(x>=-1 & x<=1);
            end
            dx=x-model.x_ref;
            if feasible, Jbest=min(Jbest,J+dx.'*model.Qf*dx); end
        end
    end
end
fprintf('Exhaustive numerical optimum: %.12f\n',Jbest);
assert(cert.lower_bound<=Jbest+1e-10 && Jbest<=cert.upper_bound+1e-10);
