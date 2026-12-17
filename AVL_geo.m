
% A function which takes in basic geometry and returns an AVL file for that
% aircraft
function file = AVL_geo(b, S, t, surf_s, surf_e, surf_c, surf_q)

    % b = span, in m
    % S = area, in m^2
    % t = taper ratio, (tip chord)/(root chord)
    % surf_s = control surface start location, as fraction of half span
    % surf_e = control surface end location, as fraction of half span
    % surf_c = control surface chordwise length, as fraction of local chord
    % surf_q = total quantity of control surfaces
    % Assumes conventional configuration

    % Potential additions (fixed for now)
    swe = 0;
    dih = 5;
    inc = 0;
    twi = 2;
    V_h = 0.5;
    H_AR = 3;
    H_t = 0.5;
    H_sc = 0.4;
    V_v = 0.05;
    V_AR = 1.5;
    V_t = 0.5;
    V_sc = 0.4;
    T_mom = b*0.5;
    NACA = 2412;
    N_chord = 6;
    N_span = 24;
    N_span_t = 8;
    S_space = 0;
    fname = 'aircraft.avl';
    acname = 'Aircraft';

    % Useful terms
    AR = b^2/S;
    if AR < 4
        warning('AR = %.2f < 4, sizing assumptions invalid', AR);
    end

    % Wing planform
    hb = b/2;
    cr = 2*S/(b*(1+t));
    ct = t*cr;
    mac = (2/3)*cr*(1+t+t^2)/(1+t);
    y_mac = (b/6)*(1+2*t)/(1+t);
    x_ac = y_mac*tand(swe) + 0.25*mac;

    % Horizontal tail
    Sh = V_h*S*mac/T_mom;
    bh = sqrt(H_AR*Sh);
    crh = 2*Sh/(bh*(1+H_t));
    cth = H_t*crh;
    mach_ = (2/3)*crh*(1+H_t+H_t^2)/(1+H_t);

    ysh = (bh/6)*(1+2*H_t)/(1+H_t);
    xh_mac = (crh-cth)*ysh/(bh/2);
    xh = x_ac + T_mom - 0.25*mach_ - xh_mac;
    xh_tip = xh + (crh-cth);

    xhh_r = 1-H_sc;
    xhh_t = max(0,1-H_sc*crh/cth);

    % Vertical tail
    Sv = V_v*S*b/T_mom;
    hv = sqrt(V_AR*Sv);
    crv = 2*Sv/(hv*(1+V_t));
    ctv = V_t*crv;
    macv = (2/3)*crv*(1+V_t+V_t^2)/(1+V_t);

    zsv = (hv/3)*(1+2*V_t)/(1+V_t);
    xv_mac = (crv-ctv)*zsv/hv;
    xv = x_ac + T_mom - 0.25*macv - xv_mac;
    xv_tip = xv + (crv-ctv);

    xhv_r = 1-V_sc;
    xhv_t = max(0,1-V_sc*crv/ctv);

    % Control surface layout (per half wing)
    n = floor(surf_q/2);

    if mod(surf_q,2) ~= 0
        warning(['surf_q = %d is odd; using %d total ' ...
                 'control surfaces (%d per side)'], ...
                 surf_q,2*n,n);
    end

    yb = hb*linspace(surf_s,surf_e,n+1);

    if n == 0
        yb = [];
    end

    ys = unique(round([0,yb,hb],10));
    tol = 1e-9*hb;

    % Create AVL geometry file
    file = '';

    file = [file sprintf('%s\n\n',acname)];
    file = [file sprintf('#==================================================\n\n')];
    file = [file sprintf('0.0 Mach\n')];
    file = [file sprintf('0 0 0 iYsym iZsym Zsym\n')];
    file = [file sprintf('%.6g %.6g %.6g Sref Cref Bref\n',S,mac,b)];
    file = [file sprintf('%.6g 0 0 Xref Yref Zref\n',x_ac)];
    file = [file sprintf('0.07 CDp\n\n')];
    file = [file sprintf('#==================================================\n\n')];

    % WING (Can't use symmetry because surfaces are adjsuted independently)

    for side = [-1,1]
        if side == -1
            order = numel(ys):-1:1; % left: tip to root (increasing y)
        else
            order = 1:numel(ys);
        end

        if side == 1
            side_name = 'Right';
        else
            side_name = 'Left';
        end

        file = [file sprintf('SURFACE\nWing %s\n',side_name)];
        file = [file sprintf('%d 1.0\n',N_chord)];

        file = [file sprintf('\n# Xle Yle Zle chord angle Nspan Sspace\n')];

        for k = order
        
            y = ys(k);
        
            chord = cr+(ct-cr)*y/hb;
            xle = y*tand(swe);
            zle = y*tand(dih);
            ainc = inc+twi*y/hb;
            y_signed = side*y;
        
            % Spanwise strips between this section and the NEXT one in the file
            if side == 1
                if k < numel(ys), nsp = max(2,round(N_span*(ys(k+1)-y)/hb)); else, nsp = 1; end
            else
                if k > 1,         nsp = max(2,round(N_span*(y-ys(k-1))/hb)); else, nsp = 1; end
            end
        
            file = [file sprintf('#---------------------------\nSECTION\n')];
            file = [file sprintf('%.6g %.6g %.6g %.6g %.6g %d %g\n', ...
                xle,y_signed,zle,chord,ainc,nsp,S_space)];
        
            % Control surfaces
            for i = 1:n
                if y >= yb(i)-tol && y <= yb(i+1)+tol
                    if side == 1
                        cs_name = sprintf('R_Aileron_%d',i);
                    else
                        cs_name = sprintf('L_Aileron_%d',i);
                    end
                    file = [file sprintf('CONTROL\n')];
                    file = [file sprintf('#Cname Cgain Xhinge HingeVec SgnDup\n')];
                    file = [file sprintf('%s 1.0 %.6g 0.0 0.0 0.0 1.0\n', cs_name, 1-surf_c)];
                end
            end
        
            file = [file sprintf('NACA\n%04d\n',NACA)];
        end

        file = [file newline];

    end

    % HORIZONTAL TAIL
    file = [file sprintf('#==================================================\n\n')];
    file = [file sprintf('SURFACE\nHorizontal tail\n')];
    file = [file sprintf('%d 1.0\n',max(3,N_chord-1))];
    file = [file sprintf('YDUPLICATE\n0.0\n')];

    file = [file sprintf('#---------------------------\nSECTION\n')];
    file = [file sprintf('%.6g %.6g %.6g %.6g 0.0 %d 0\n', ...
        xh,0,0,crh,N_span_t)];

    file = [file sprintf('CONTROL\n')];
    file = [file sprintf('#Cname Cgain Xhinge HingeVec SgnDup\n')];
    file = [file sprintf('elevator 1.0 %.6g 0.0 1.0 0.0 1.0\n',xhh_r)];
    file = [file sprintf('NACA\n0012\n')];

    file = [file sprintf('#---------------------------\nSECTION\n')];
    file = [file sprintf('%.6g %.6g %.6g %.6g 0.0 1 0\n', ...
        xh_tip,bh/2,0,cth)];

    file = [file sprintf('CONTROL\n')];
    file = [file sprintf('#Cname Cgain Xhinge HingeVec SgnDup\n')];
    file = [file sprintf('elevator 1.0 %.6g 0.0 1.0 0.0 1.0\n',xhh_t)];
    file = [file sprintf('NACA\n0012\n\n')];

    % VERTICAL TAIL
    file = [file sprintf('#==================================================\n\n')];
    file = [file sprintf('SURFACE\nVertical tail\n')];
    file = [file sprintf('%d 1.0\n',max(3,N_chord-1))];

    file = [file sprintf('#---------------------------\nSECTION\n')];
    file = [file sprintf('%.6g %.6g %.6g %.6g 0.0 %d 0\n', ...
        xv,0,0,crv,N_span_t)];

    file = [file sprintf('CONTROL\n')];
    file = [file sprintf('#Cname Cgain Xhinge HingeVec SgnDup\n')];
    file = [file sprintf('rudder 1.0 %.6g 0.0 0.0 1.0 1.0\n',xhv_r)];
    file = [file sprintf('NACA\n0012\n')];

    file = [file sprintf('#---------------------------\nSECTION\n')];
    file = [file sprintf('%.6g %.6g %.6g %.6g 0.0 1 0\n', ...
        xv_tip,0,hv,ctv)];

    file = [file sprintf('CONTROL\n')];
    file = [file sprintf('#Cname Cgain Xhinge HingeVec SgnDup\n')];
    file = [file sprintf('rudder 1.0 %.6g 0.0 0.0 1.0 1.0\n',xhv_t)];
    file = [file sprintf('NACA\n0012\n')];

    % Write to disk
    fid = fopen(fname,'w');

    if fid < 0
        warning('Could not open %s for writing; file text returned only.',fname);
    else
        fprintf(fid,'%s',file);
        fclose(fid);
    end

end
