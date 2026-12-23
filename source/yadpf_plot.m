function yadpf_plot(dpf, line_style)
% Plot the optimal inputs and the optimal states
%
% Syntax:  yadpf_plot(dpf, line_style)
%
% Inputs:
%    dpf - The data structure for the optimal control problem
%    line_style  - The line style, similar to the line style as in the
%                  ordinary plot command
%
% Outputs: -   
%
% Author:
%   Auralius Manurung
%   Universitas Pertamina 
%   auralius.manurung@ieee.org

%------------- BEGIN CODE --------------
if nargin < 2
    line_style = '-';
end

% MDP traces have nonuniform expected arrival times and one more
% state than input. Do not interpret these as sampled trajectories.
if isfield(dpf, 'method') && strcmp(dpf.method, 'mdp')
    plot_mdp_trace(dpf, line_style);
    return;
end

n =  length(dpf.u_star{1});
tf = n * dpf.T_dyn;
t = linspace(0, tf, n);

figure

total_plots = dpf.n_states + dpf.n_inputs;
active_plot = 1;

for i = 1 : dpf.n_states
    subplot(total_plots, 1, active_plot)
    hold on;
    plot(t, dpf.x_star{i}, line_style, 'LineWidth', 2)
    line([0 t(end)], [dpf.lb(i) dpf.lb(i)],'LineStyle','--', 'Color', 'red')
    line([0 t(end)], [dpf.ub(i) dpf.ub(i)],'LineStyle','--', 'Color', 'red')
    xlabel('t', 'Interpreter','latex')
    ylabel(['$x_' num2str(i) '(t)$'], 'Interpreter','latex')
    xlim([0 t(end)])

    active_plot = active_plot + 1;
end

for i = 1 : dpf.n_inputs
    subplot(total_plots, 1, active_plot)
    hold on;
    stairs(t, dpf.u_star{i}, line_style, 'LineWidth', 2)
    line([0 t(end)], [min(dpf.inputs{i}) min(dpf.inputs{i})],'LineStyle','--', 'Color', 'red')
    line([0 t(end)], [max(dpf.inputs{i}) max(dpf.inputs{i})],'LineStyle','--', 'Color', 'red')
    xlabel('t', 'Interpreter','latex')
    ylabel(['$u_' num2str(i) '(t)$'], 'Interpreter','latex')
    xlim([0 t(end)])

    active_plot = active_plot + 1;
end

if strcmp(dpf.method, 'vi') == 1 % Plot the cost evolution
    figure;
    hold on;
    plot(dpf.delta_J, 'LineWidth', 2);
    line ([1 dpf.n_iter], [1 0],'LineStyle','--', 'Color', 'red');
    title("Cost Evolution");
    xlabel('#Iteration');
    xlim ([1 dpf.n_iter]);
    ylim([0, max(dpf.delta_J)]);
end

end
%------------- END OF CODE --------------

function plot_mdp_trace(dpf, line_style)
% Plot the nominal path against expected arrival time, not E[x(t)].
assert(isfield(dpf, 't_star'), 'Run yadpf_mdptrace before plotting.');
t = dpf.t_star(:);
tmax = max(t(end), dpf.T_ocp);
nplots = dpf.n_states + dpf.n_inputs;

figure
for i = 1 : dpf.n_states
    subplot(nplots, 1, i)
    hold on
    stairs(t, dpf.x_star{i}, line_style, 'LineWidth', 2)
    if numel(t) == 1
        plot(t, dpf.x_star{i}, 'o');
    end
    line([0 tmax], [dpf.lb(i) dpf.lb(i)], ...
        'LineStyle','--','Color','red')
    line([0 tmax], [dpf.ub(i) dpf.ub(i)], ...
        'LineStyle','--','Color','red')
    xlabel('Expected arrival time')
    ylabel(['x_' num2str(i)])
    xlim([0 tmax])
end

for i = 1 : dpf.n_inputs
    subplot(nplots, 1, dpf.n_states+i)
    hold on
    u = dpf.u_star{i}(:);
    if ~isempty(u)
        stairs(t, [u; u(end)], line_style, 'LineWidth', 2)
    end
    line([0 tmax], [min(dpf.inputs{i}) min(dpf.inputs{i})], ...
        'LineStyle','--','Color','red')
    line([0 tmax], [max(dpf.inputs{i}) max(dpf.inputs{i})], ...
        'LineStyle','--','Color','red')
    xlabel('Expected arrival time')
    ylabel(['u_' num2str(i)])
    xlim([0 tmax])
end

figure
semilogy(1:dpf.n_iter, max(dpf.delta_J, eps), 'LineWidth', 2);
xlabel('Iteration');
ylabel('Maximum change in J');
title('Value iteration convergence');
grid on
end
