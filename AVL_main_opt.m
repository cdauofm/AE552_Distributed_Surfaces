clear; clc; close all;

%% Geometry and conditions
b = 10; S = 10; t = 0.5;
surf_s = 0; surf_e = 1; surf_c = 0.3; surf_q = 6;
n  = floor(surf_q/2);
nU = 2*n; % unknowns: [L1..Ln, R1..Rn], inboard first

Cond.alpha = 3;  Cond.beta = 0;  Cond.Mach = 0.05;
Cond.V = 15;     Cond.rho = 1.225;
Cond.Sref = S;   Cond.Bref = b;  Cond.Cref = b^2/S;  Cond.Xref = 0;

AVL_geo(b,S,t,surf_s,surf_e,surf_c,surf_q);

% Section order -> AVL control order
toAVL = @(u) [u(n:-1:1), u(n+1:2*n), 0, 0];   % elevator = rudder = 0

type = 3;

%% Baseline run -> total wing lift
q  = 0.5*Cond.rho*Cond.V^2;
AVL_run(Cond, toAVL(zeros(1,nU)));
S0 = AVL_strips();
isW = startsWith(S0.Surface,'Wing');
L0 = sum(q*S0.cl(isW).*S0.Area(isW));

% Mirror check: with zero deflection, left and right must match
m0 = Section_loads(S0, Cond, b, surf_s, surf_e, surf_q, L0, 0, type);
assert(max(abs(m0(1:n) - m0(n+1:end))) < 0.02*max(abs(m0)), ...
    'Left/right not symmetric at zero deflection: check wing geometry order.');

%% Target
Ltot = L0;
Mtot = 0.15 * (Ltot * 0.5 * (b/2)); % positive = more lift on right
[~, targ] = Section_loads(S0, Cond, b, surf_s, surf_e, surf_q, Ltot, Mtot, type);
targ = targ(:);

%% Sensitivity matrix by finite difference
du = 2; % deg perturbation
u0 = zeros(1,nU);
base = AVL_eval_sections(u0, type);
J = zeros(nU);
for k = 1:nU
    uk = u0;  uk(k) = uk(k) + du;
    J(:,k) = (AVL_eval_sections(uk, type) - base) / du; % N per deg
end
% disp('Sensitivity J (N/deg), rows = sections, cols = surfaces:'); disp(J)

%% Iterate
lim     = 20; % deflection limit (deg)
lam     = 1e-3 * norm(J)^2; % regularization
tol     = 0.02; % relative error tolerance
maxIter = 8;
u = u0;

for it = 1:maxIter
    meas = AVL_eval_sections(u, type);
    err  = targ - meas;
    rel  = norm(err)/norm(targ);
    fprintf('iter %d: rel err = %.4f   u = %s\n', it, rel, mat2str(u,3));
    if rel < tol, break, end

    step = (J'*J + lam*eye(nU)) \ (J'*err);
    u = min(max(u + step', -lim), lim);
end

if any(abs(u) >= lim - 1e-9)
    warning('A surface is saturated at +/-%g deg: target may be unreachable.', lim);
end

%% Plot
AVL_run(Cond, toAVL(u));
Sf = AVL_strips();
[meas_f, targ_f] = Section_loads(Sf, Cond, b, surf_s, surf_e, surf_q, Ltot, Mtot, type);
Plot_dist(Sf, Cond, b, surf_s, surf_e, surf_q, Ltot, Mtot, meas_f, targ_f, u, type);