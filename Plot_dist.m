function Plot_dist(S, Cond, b, surf_s, surf_e, surf_q, Ltot, Mtot, meas, targ, u, type)
    % S          = strip table from AVL_strips (for the deflections being plotted)
    % meas, targ = section loads (N), ordered [L1..Ln, R1..Rn], from Section_loads
    % type specifies distribution (2 = eff, 3 = mom, else = std)

    n  = floor(surf_q/2);
    hb = b/2;
    yb = hb*linspace(surf_s,surf_e,n+1);
    q  = 0.5*Cond.rho*Cond.V^2;

    % Continuous target (N/m): Lift_dist returns N per point, so divide by dy
    [ld, yt] = Lift_dist(b, Ltot, Mtot, type);
    t_cont = ld / (yt(2)-yt(1));

    % Continuous AVL (N/m): strip lift per span = q * cl * chord = q * c_cl
    isW = startsWith(S.Surface,'Wing');
    y_a = S.Yle(isW);
    [y_a,idx] = sort(y_a);
    a_cont = q * S.c_cl(isW);
    a_cont = a_cont(idx);

    % Discretized lines: one horizontal segment per section, NaN-separated
    xs = []; ts = []; as = [];
    for i = n:-1:1 % left side, outboard to inboard
        [xs,ts,as] = addStep(xs,ts,as,-yb(i+1),-yb(i), targ(i),   meas(i));
    end
    for i = 1:n % right side, inboard to outboard
        [xs,ts,as] = addStep(xs,ts,as, yb(i), yb(i+1), targ(n+i), meas(n+i));
    end

    figure; hold on; grid on; box on;
    plot(yt,  t_cont, '-',  'Color',[0 0.447 0.741], 'LineWidth',1.2, ...
        'DisplayName','Target (continuous)');
    plot(xs,  ts,     '--', 'Color',[0 0.447 0.741], 'LineWidth',2.5, ...
        'DisplayName','Target (per section)');
    plot(y_a, a_cont, '-',  'Color',[0.85 0.325 0.098], 'LineWidth',1.2, ...
        'DisplayName','AVL (continuous)');
    plot(xs,  as,     '--', 'Color',[0.85 0.325 0.098], 'LineWidth',2.5, ...
        'DisplayName','AVL (per section)');

    % Deflection labels above each AVL per-section step
    for i = 1:n
        % Left side: section i spans [-yb(i+1), -yb(i)]
        text(-(yb(i)+yb(i+1))/2, meas(i)/(yb(i+1)-yb(i))+ 0.02*max(ylim), ...
            sprintf('%.2f°', u(i)), ...
            'HorizontalAlignment','center','VerticalAlignment','bottom', ...
            'Color',[0 0 0],'FontWeight','bold');
        % Right side: section i spans [yb(i), yb(i+1)]
        text((yb(i)+yb(i+1))/2, meas(n+i)/(yb(i+1)-yb(i))+ 0.02*max(ylim), ...
            sprintf('%.2f°', u(n+i)), ...
            'HorizontalAlignment','center','VerticalAlignment','bottom', ...
            'Color',[0 0 0],'FontWeight','bold');
    end

    xlabel('y (m)'); ylabel('Lift per unit span (N/m)');
    title('Spanwise lift distribution');
    legend('Location','south');

    % Integrated quantities (whole wing, wing strips only)
    T.L = trapz(yt, t_cont);
    T.Mroll = trapz(yt, yt .* t_cont);
    T.RootL = trapz(-yt(yt<0) .* ld(yt<0));
    T.RootR = trapz( yt(yt>0) .* ld(yt>0));

    % AVL: strip lift = q * cl * strip area, at strip y
    yW    = S.Yle(isW);
    liftW = q * S.cl(isW) .* S.Area(isW); % N per strip
    A.L     = sum(liftW);
    A.Mroll = sum(yW .* liftW);
    A.RootL = sum(-yW(yW<0) .* liftW(yW<0));
    A.RootR = sum( yW(yW>0) .* liftW(yW>0));
    T.e = spanEff(yt,  t_cont, b, 60);
    A.e = spanEff(y_a, a_cont, b, 60);

    fprintf('\nLift distribution summary\n');
    fprintf('                          Target     AVL        delta\n');
    fprintf('Total lift (N)        %10.2f %10.2f %10.4f\n', T.L, A.L, (A.L-T.L)/T.L);
    fprintf('Span efficiency e     %10.2f %10.2f %10.4f\n', T.e, A.e, (A.e-T.e)/T.e);
    fprintf('Roll moment (N*m)     %10.2f %10.2f %10.4f\n', T.Mroll, A.Mroll, (A.Mroll-T.Mroll)/T.Mroll);
    fprintf('Root bending, L (N*m) %10.2f %10.2f %10.4f\n', T.RootL, A.RootL, (A.RootL-T.RootL)/T.RootL);
    fprintf('Root bending, R (N*m) %10.2f %10.2f %10.4f\n', T.RootR, A.RootR, (A.RootR-T.RootR)/T.RootR);
    fprintf('\n\n');

end

function [xs,ts,as] = addStep(xs,ts,as,lo,hi,tval,aval)
    w = hi - lo;
    xs = [xs, lo, hi, NaN];
    ts = [ts, tval/w, tval/w, NaN];
    as = [as, aval/w, aval/w, NaN];
end

function e = spanEff(y, lp, b, nTerms)
    % Span efficiency from a spanwise load distribution via lifting-line Fourier series
    % y  : spanwise positions (m), ascending
    % lp : load per unit span (N/m)
    y = y(:);  lp = lp(:);

    % Pin the tips to zero load if the data doesn't reach them
    if y(1)   > -b/2 + 1e-9, y = [-b/2; y]; lp = [0; lp]; end
    if y(end) <  b/2 - 1e-9, y = [y;  b/2]; lp = [lp; 0]; end

    th  = linspace(0, pi, 4001)';
    yth = -(b/2)*cos(th);
    l   = interp1(y, lp, yth, 'linear');

    B = zeros(nTerms,1);
    for k = 1:nTerms
        B(k) = (2/pi) * trapz(th, l .* sin(k*th));
    end
    e = B(1)^2 / sum((1:nTerms)' .* B.^2);
end