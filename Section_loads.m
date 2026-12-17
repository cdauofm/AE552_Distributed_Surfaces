function [meas, targ] = Section_loads(S, Cond, b, surf_s, surf_e, surf_q, Ltot, Mtot, type)
    % Returns loads (N) per aileron section, ordered
    % [Left 1..n, Right 1..n] with 1 = most inboard.
    % type specifies distribution (2 = eff, 3 = mom, else = std)
    
    n  = floor(surf_q/2);
    hb = b/2;
    yb = hb*linspace(surf_s,surf_e,n+1);
    q  = 0.5*Cond.rho*Cond.V^2;

    isWing = startsWith(S.Surface,'Wing');
    y      = S.Yle(isWing);
    lift   = q*S.cl(isWing).*S.Area(isWing);

    [ld, yt] = Lift_dist(b, Ltot, Mtot, type); % ld is per point (N)

    meas = zeros(1,2*n);  targ = zeros(1,2*n);
    for i = 1:n
        lo = yb(i);  hi = yb(i+1);
        % Left (negative y)
        inL = y  >= -hi & y  < -lo;   tL = yt >= -hi & yt < -lo;
        meas(i)   = sum(lift(inL));   targ(i)   = sum(ld(tL));
        % Right
        inR = y  >= lo & y  < hi;     tR = yt >= lo & yt < hi;
        meas(n+i) = sum(lift(inR));   targ(n+i) = sum(ld(tR));
    end
end