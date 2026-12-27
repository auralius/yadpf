function model = yadpf_cert_model(model,n,m)
% Validate/normalize the declarative, already-discretized certificate model.
% Exact PSD and Hill-domain checks are repeated by the Python verifier.
validateattributes(model.A,{'numeric'},{'real','finite','size',[n n]});
validateattributes(model.B,{'numeric'},{'real','finite','size',[n m]});
validateattributes(model.R,{'numeric'},{'real','finite','size',[m m]});
model.A=double(model.A); model.B=double(model.B); model.R=double(model.R);
if ~isfield(model,'c'), model.c=zeros(n,1); end
if ~isfield(model,'u_ref'), model.u_ref=zeros(m,1); end
validateattributes(model.c,{'numeric'},{'real','finite','vector','numel',n});
validateattributes(model.u_ref,{'numeric'},{'real','finite','vector','numel',m});
model.c=double(model.c(:)); model.u_ref=double(model.u_ref(:));
assert(isfield(model,'cost_type'),'Specify model.cost_type.');
model.cost_type=validatestring(model.cost_type,{'quadratic','hill'});
% Reject unrecognized fields instead of silently ignoring extra constraints.
common={'A','B','c','R','u_ref','cost_type'};
if strcmp(model.cost_type,'quadratic')
    allowed=[common {'Q','Qf','x_ref'}];
else
    allowed=[common {'H','target','weight','terminal_weight'}];
end
assert(all(ismember(fieldnames(model),allowed)), ...
    'Unsupported certificate model field. Only declared sampled box and supported costs are certified.');
switch model.cost_type
    case 'quadratic'
        validateattributes(model.Q,{'numeric'},{'real','finite','size',[n n]});
        validateattributes(model.Qf,{'numeric'},{'real','finite','size',[n n]});
        if ~isfield(model,'x_ref'), model.x_ref=zeros(n,1); end
        validateattributes(model.x_ref,{'numeric'},{'real','finite','vector','numel',n});
        model.Q=double(model.Q); model.Qf=double(model.Qf);
        model.x_ref=double(model.x_ref(:));
    case 'hill'
        validateattributes(model.H,{'numeric'},{'real','finite','vector','numel',n});
        if ~isfield(model,'target'), model.target=0.5; end
        if ~isfield(model,'weight'), model.weight=1; end
        if ~isfield(model,'terminal_weight'), model.terminal_weight=10; end
        validateattributes(model.target,{'numeric'},{'real','finite','scalar','>=',0,'<=',1});
        validateattributes(model.weight,{'numeric'},{'real','finite','scalar','nonnegative'});
        validateattributes(model.terminal_weight,{'numeric'},{'real','finite','scalar','nonnegative'});
        model.H=double(model.H(:).');
        model.target=double(model.target);
        model.weight=double(model.weight);
        model.terminal_weight=double(model.terminal_weight);
end
end
