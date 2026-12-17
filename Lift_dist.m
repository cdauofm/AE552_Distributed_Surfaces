% A function which takes in span and desired loads and moments and
% returns an approximately ideal lift distribution
function [lift_dist, y] = Lift_dist(b, L, mom, type, sin_ratio)
    % b = span, in m
    % L = total lift desired (N)
    % mom = total roll moment desired (N*m)
    % type = distribution (2 = elliptical + mirrored elliptical,
    %                      3 = reduced root moment, else = standard)
    % sin_ratio = (type 3 only) fraction of total lift carried by the
    %             central sinusoid, 0..1  (default 0.3)

    if nargin < 4, type = 1; end
    if nargin < 5, sin_ratio = 0.5; end

    N = 250; % number of points per half-span for analysis
    y = linspace(-b/2,b/2,2*N);
    eta = 2*y/b;
    dy = y(2)-y(1);

    f = sqrt(max(0, 1-eta.^2)); % elliptical(symmetric)

    if type == 2 % elliptical L, sinusoidal M peaking at the tips
        % Odd about eta = 0, magnitude 1 at the tips
        g = sin(pi*eta);

        a_f = L / trapz(y,f);
        a_g = mom / trapz(y, y.*g);

        lift = a_f*f + a_g*g;

    elseif type == 3 % Reduced root moment
    
        % Symmetric sinusoid:
        % Zero at both wing tips, maximum at the center
        s = cos(pi*eta/2);
    
        % Antisymmetric sinusoid:
        % Opposite directions on left and right wings
        % Single discontinuity at the center
        g = sign(eta).*s;
    
        % Symmetric shapes carry lift, antisymmetric shape carries moment
        a_s = sin_ratio*L / trapz(y,s);
        a_f = (1-sin_ratio)*L / trapz(y,f);
        a_g = mom / trapz(y,y.*g);
    
        lift = a_f*f + a_s*s + a_g*g;

    else % Standard: elliptical L, M "block" at each tip
        for i = 1:length(eta)
            off = 0.4;
            if eta(i) > 1-off
                g(i) = 1;
            elseif eta(i) < off-1
                g(i) = -1;
            else
                g(i) = 0;
            end
        end

        a_f = L / trapz(y,f);
        a_g = mom / trapz(y, y.*g);

        lift = a_f*f + a_g*g;
    end

    lift_dist = lift * dy; % load per point (N)
end