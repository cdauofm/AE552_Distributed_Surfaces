clear; clc; close all;

%% Geometry and conditions
b = 10; S = 10; t = 0.5;
surf_s = 0.15; surf_e = 1; surf_c = 0.3; surf_q = 6;
n  = floor(surf_q/2);
nU = 2*n;

Cond.alpha = 3;  Cond.beta = 0;  Cond.Mach = 0.05;
Cond.V = 15;     Cond.rho = 1.225;
Cond.Sref = S;   Cond.Bref = b;  Cond.Cref = b^2/S;  Cond.Xref = 0;

AVL_geo(b,S,t,surf_s,surf_e,surf_c,surf_q);

toAVL = @(u) [u(n:-1:1), u(n+1:2*n), 0, 0]; % elevator = rudder = 0

type = 1;

%% Total wing lift and target
q  = 0.5*Cond.rho*Cond.V^2;
AVL_run(Cond, toAVL(zeros(1,nU)));
S0 = AVL_strips();
isW = startsWith(S0.Surface,'Wing');
L0 = sum(q*S0.cl(isW).*S0.Area(isW));

m0 = Section_loads(S0, Cond, b, surf_s, surf_e, surf_q, L0, 0, type);
assert(max(abs(m0(1:n) - m0(n+1:end))) < 0.02*max(abs(m0)), ...
    'Left/right not symmetric at zero deflection: check wing geometry order.');

Ltot = L0*2;
Mtot = 0.25 * (Ltot * 0.5 * (b/2));   % positive = more lift on right
[~, targ] = Section_loads(S0, Cond, b, surf_s, surf_e, surf_q, Ltot, Mtot, type);
targ = targ(:);

%% Controller
% The controller knows: its own deflection, the measured
% section load, and the target load. 
% A nominal control effectiveness is used to convert a load error
% into degrees. Sets the scale of the gain; Kp then sets how aggressive it is.
hb  = b/2;
cr  = 2*S/(b*(1+t));
ct  = t*cr;
yb  = hb*linspace(surf_s, surf_e, n+1);
chordAt = @(y) cr + (ct-cr)*y/hb;
secArea = zeros(1,n); % planform area of each section (one side)
for i = 1:n
    secArea(i) = 0.5*(chordAt(yb(i)) + chordAt(yb(i+1)))*(yb(i+1)-yb(i));
end
secArea = [secArea, secArea]; % same for left and right

cl_delta = 0.035; % assumed lift-coeff change per deg of flap (3D, rough)
G_nom    = q * secArea(:) * cl_delta; % nominal N/deg per section (column)

Kp      = 0.5; % proportional (gain)
lim     = 20; % deflection limit (deg)
maxStep = 2; % actuator rate limit (deg per iteration)
noise   = 0.02; % sensor noise, fraction of target RMS
tol     = 0.01; % relative error tolerance
maxIter = 100;

%% Iterate (proportional control on measured section load)
u    = zeros(nU,1); % column, section order
hist_rel = nan(1,maxIter);
hist_u   = nan(nU,maxIter);

for it = 1:maxIter
    meas = sensorLoads(u', Cond, toAVL, b, surf_s, surf_e, surf_q, type); % "load cell" readings
    meas = meas(:);
    if noise > 0
        meas = meas + noise*rms(targ)*randn(size(meas));
    end

    err = targ - meas;
    rel = norm(err)/norm(targ);
    hist_rel(it) = rel;  hist_u(:,it) = u;
    fprintf('iter %2d: rel err = %.4f   u = %s\n', it, rel, mat2str(u',3));
    if rel < tol, break, end

    du = Kp * err ./ G_nom; % P control
    du = min(max(du, -maxStep), maxStep); % actuator rate limit
    u  = min(max(u + du, -lim), lim); % deflection limit
end

if any(abs(u) >= lim - 1e-9)
    warning('A surface is saturated at +/-%g deg: target may be unreachable.', lim);
end
if rel >= tol
    warning('Did not reach tol = %.3f in %d iterations (rel err = %.4f).', tol, maxIter, rel);
end

%% Plots
AVL_run(Cond, toAVL(u'));
Sf = AVL_strips();
[meas_f, targ_f] = Section_loads(Sf, Cond, b, surf_s, surf_e, surf_q, Ltot, Mtot, type);
Plot_dist(Sf, Cond, b, surf_s, surf_e, surf_q, Ltot, Mtot, meas_f, targ_f, u', type);

figure;
semilogy(0:find(~isnan(hist_rel),1,'last')-1, hist_rel(~isnan(hist_rel)), '-o', 'LineWidth',1.5);
grid on; xlabel('Iteration'); ylabel('Relative load error');
title('Proportional controller convergence');

%% "sensor"
function m = sensorLoads(u, Cond, toAVL, b, surf_s, surf_e, surf_q, type)
    % Runs AVL at deflections u and returns the load on each aileron section (N)
    AVL_run(Cond, toAVL(u));
    St = AVL_strips();
    m  = Section_loads(St, Cond, b, surf_s, surf_e, surf_q, 1, 0, type);
end