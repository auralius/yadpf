%%
% Stochastic shortest path on a terrain.
%
% Extends ex06_dpa_terrain_shortest_path.m to an undiscounted MDP.
% Cardinal movements (E, W, N, S) are more reliable than diagonals.
% Each attempt takes one time unit, whether successful or not.
% An unsuccessful movement leaves the vehicle at its current cell.
% Uphill cost is charged only when the movement succeeds.
% The path is traced directly from the policy; no stochastic simulation.
%
% Requires YADPF, including yadpf_mdpsolve.m, yadpf_mdptrace.m,
% and the MDP-compatible yadpf_plot.m, plus Terrain1.mat.
%
clear
close all
clc

%% Terrain and problem parameters
load('Terrain1.mat', 'T');
%load('Terrain2.mat', 'T');
[nr, nc] = size(T);

x0 = [1 1];
xf = [50 60];

assert(all(x0 >= 1) && x0(1) <= nr && x0(2) <= nc);
assert(all(xf >= 1) && xf(1) <= nr && xf(2) <= nc);

p_cardinal = 0.90;    % Successful E, W, N, or S movement
p_diagonal = 0.40;    % Successful diagonal movement
w_uphill   = 2;       % Same uphill weight as deterministic ex06

assert(p_cardinal > 0 && p_cardinal <= 1);
assert(p_diagonal > 0 && p_diagonal <= 1);
assert(w_uphill >= 0);

%% Setup the states and the inputs
X  = 1:nr;
Y  = 1:nc;
Ux = [-1 0 1];
Uy = [-1 0 1];

nX = [numel(X), numel(Y)];
nU = [numel(Ux), numel(Uy)];
nXX = prod(nX);
nUU = prod(nU);

% The order matches YADPF: first dimension varies fastest.
[sx, sy] = ndgrid(X, Y);
[ax, ay] = ndgrid(Ux, Uy);

% Each column is a state; each row is a joint input.
SX = repmat(sx(:).', nUU, 1);
SY = repmat(sy(:).', nUU, 1);
UX = repmat(ax(:), 1, nXX);
UY = repmat(ay(:), 1, nXX);

%% Prepare the MDP structure
dpf.states        = {X, Y};
dpf.inputs        = {Ux, Uy};
dpf.T_ocp         = 1;
dpf.max_iter      = 2000;
dpf.goal_nodes    = sub2ind(nX, xf(1), xf(2));
dpf.stage_cost_fn = @(X,U,k,dt) stage_cost_fn( ...
    X,U,dt,T,xf,p_cardinal,p_diagonal,w_uphill);

% Each action has two possible outcomes: success or failure.
% Branch 1: move to the commanded cell with probability p.
% Branch 2: remain at the original cell with probability 1-p.
[X_to, Y_to, p] = transition_fn( ...
    SX,SY,UX,UY,T,xf,p_cardinal,p_diagonal);

dpf.next_ind(:,:,1) = uint32(sub2ind(nX, X_to, Y_to));
dpf.next_ind(:,:,2) = uint32(sub2ind(nX, SX, SY));

dpf.prob(:,:,1) = p;
dpf.prob(:,:,2) = 1-p;

% The goal is absorbing and has zero stage cost.
% Out-of-bound commands and the zero-displacement command are self-loops.
clear SX SY UX UY X_to Y_to p sx sy ax ay;

%% Solve, trace and plot the results
dpf = yadpf_mdpsolve(dpf, 1e-8);
dpf = yadpf_mdptrace(dpf, x0);
yadpf_plot(dpf, '-');

%% Additional plotting
px = dpf.x_star{1};
py = dpf.x_star{2};
pz = T(sub2ind(nX, px, py));

figure
hold on
surf(T');
plot3(px, py, pz+0.05, '-r', 'LineWidth',2);
plot3(px(1), py(1), pz(1)+0.05, 'go', 'MarkerFaceColor','g');
plot3(px(end), py(end), pz(end)+0.05, 'mo', 'MarkerFaceColor','m');
view([-46.1 49.7]);
xlabel('x')
ylabel('y')
zlabel('Elevation')
title('Optimal path')
axis equal
colorbar
grid on

%% Expected cost-to-go and stationary policy
Jmap = reshape(dpf.J, nX);
Ustar = reshape(Ux(double(dpf.U_star_matrix{1})), nX);
Vstar = reshape(Uy(double(dpf.U_star_matrix{2})), nX);
Ustar(dpf.goal_nodes) = 0;
Vstar(dpf.goal_nodes) = 0;

[gx, gy] = ndgrid(X, Y);
ix = 1:3:nr;
iy = 1:3:nc;

figure
imagesc(X, Y, Jmap')
set(gca, 'YDir', 'normal')
axis equal tight
colorbar
hold on
quiver(gx(ix,iy), gy(ix,iy), Ustar(ix,iy), Vstar(ix,iy), ...
    0.5, 'k', 'LineWidth',0.8);
plot(px,py,'-w','LineWidth',1.5);
plot(x0(1),x0(2),'go','MarkerFaceColor','g');
plot(xf(1),xf(2),'mo','MarkerFaceColor','m');
xlabel('x')
ylabel('y')
title('Expected cost-to-go and optimal policy')
grid on

%% Results
fprintf('Expected travel time : %.6f\n', dpf.trace_expected_time);
fprintf('Expected total cost  : %.6f\n', dpf.J(dpf.state_ind_star(1)));

%% Transition model
function [xn, yn, p, uphill] = transition_fn( ...
    x,y,ux,uy,T,xf,p_cardinal,p_diagonal)

    [nr,nc] = size(T);
    xn = x + ux;
    yn = y + uy;

    moving = (ux ~= 0) | (uy ~= 0);
    valid = xn >= 1 & xn <= nr & yn >= 1 & yn <= nc & moving;
    diagonal = (ux ~= 0) & (uy ~= 0);

    p = zeros(size(x));
    p(valid & ~diagonal) = p_cardinal;
    p(valid & diagonal)  = p_diagonal;

    % Invalid and stationary actions stay at the current state.
    xn(~valid) = x(~valid);
    yn(~valid) = y(~valid);

    % At the goal, both outcomes return to the goal.
    is_goal = x == xf(1) & y == xf(2);
    xn(is_goal) = x(is_goal);
    yn(is_goal) = y(is_goal);
    p(is_goal) = 1;

    from_id = sub2ind([nr,nc],x,y);
    to_id   = sub2ind([nr,nc],xn,yn);
    uphill = max(T(to_id)-T(from_id),0);
end

%% Expected one-stage cost
function J = stage_cost_fn(X,U,dt,T,xf,p_cardinal,p_diagonal,w_uphill)

    [~,~,p,uphill] = transition_fn( ...
        X{1},X{2},U{1},U{2},T,xf,p_cardinal,p_diagonal);

    % Pay for the time of every attempt. Pay the uphill cost only upon
    % successful travel, so its expectation is p*w_uphill*uphill.
    J = dt + p.*w_uphill.*uphill;
    J(X{1} == xf(1) & X{2} == xf(2)) = 0;
end
