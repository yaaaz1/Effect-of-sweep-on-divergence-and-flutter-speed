%% SWEPT-WING 2-DOF BINARY MODEL
% Frequency and damping vs speed for sweep angles Lam, plus divergence and flutter speeds.
% Matrices: book eq. 10.8-10.10, 10.14 (unswept damping) and eq. 7.44 (aero stiffness with sweep).
% Convention: s = projected semi-span (fixed), s0 = s/cos(Lam) (structural length).
% Aero damping and stiffness use prefactor s (NACA Report 1014: rho*V_n*s0 = rho*V*s, V_n = V*cos(Lam)).
% ASSUMPTION: the unswept damping form (eq. 10.14) is used for all Lam; the sweep-dependent
%             slope terms (dphi/dy, NACA eq. 6) are neglected (about 3% at 60 deg, NACA 1014).
% Divergence: first sign change of det(K_eff).
% Flutter: first speed where the damping of an oscillatory mode (f > 0.1 Hz) becomes <= 0,
%          accepted only if below the divergence speed.

clear; clc; close all

%% System parameters
d1 = 6;             % last digit
d2 = 4;             % second-last digit
d3 = 3;             % third-last digit

s  = 7.5;           % semi-span (projected)
c  = 2;             % chord
m  = 100;           % mass per unit area of wing

xf = (0.400 + 0.015 * d1) * c;   % elastic axis from nose
xA = xf - c/4;                   % distance between aerodynamic centre (c/4) and EA
e  = xA / c;                     % eccentricity

EI0 = 6.0e7;
GJ0 = 2.0e6;
EI = (0.75 + 0.06 * d3) * EI0;   % bending rigidity
GJ = (0.75 + 0.06 * d2) * GJ0;   % torsional rigidity

a = 2 * pi;         % 2D lift curve slope
rho = 1.225;        % air density
Mthetadot = -1.2;   % unsteady aero damping term

damping_Y_N = 1;    % 1 = structural proportional damping on, 0 = off
z1 = 0.01;          % structural damping ratio, mode 1
z2 = 0.01;          % structural damping ratio, mode 2

%% Speed grid
velstart = 1;       % lowest velocity [m/s]
velinc   = 0.1;     % velocity increment [m/s]
velend   = 500;     % highest velocity [m/s]
Vel = velstart : velinc : velend;
nV  = numel(Vel);

%% Sweep grid
Lamstart = -30;     % lowest sweep angle [deg]
Laminc   = 5;       % sweep increment [deg]
Lamend   = 30;      % highest sweep angle [deg]
Lam = Lamstart : Laminc : Lamend;
nL  = numel(Lam);
nM  = 4;            % 2 DOF -> 4 eigenvalues

%% Arrays
freq = NaN(nM, nV, nL);
damp = NaN(nM, nV, nL);
detK = NaN(nV, nL);

%% Loop over sweep angle
for iL = 1 : nL
    Lambda = deg2rad(Lam(iL));
    cL = cos(Lambda);
    sL = sin(Lambda);
    s0 = s / cL;

    % Inertia matrix (book eq. 10.8)
    a11 = m * s0 * c / 5;
    a12 = m * s0 / 4 * (c^2 / 2 - c * xf);
    a22 = m * s0 / 3 * (c^3 / 3 - c^2 * xf + xf^2 * c);
    A = [a11, a12; a12, a22];

    % Structural stiffness (book eq. 10.9)
    E = [4 * EI / s0^3, 0; 0, GJ / s0];

    % Proportional structural damping D = alpha*A + beta*E
    alpha = 0;
    beta  = 0;
    if damping_Y_N == 1
        omega2 = sort(eig(E, A));
        w1 = sqrt(omega2(1));
        w2 = sqrt(omega2(2));
        alpha = 2 * w1 * w2 * (z1 * w2 - z2 * w1) / (w2^2 - w1^2);
        beta  = 2 * (z2 * w2 - z1 * w1) / (w2^2 - w1^2);
    end

    for iV = 1 : nV
        V = Vel(iV);
        q = 0.5 * rho * V^2;    % dynamic pressure
        p = rho * V;

        % Aerodynamic damping (book eq. 10.14, prefactor s) + structural damping
        C_eff = p * [(c * s * a) / 10, 0; ...
                     -(c^2 * s * e * a) / 8, -(c^3 * s * Mthetadot) / 24] ...
                + alpha * A + beta * E;

        % Effective stiffness: aerodynamic (book eq. 7.44) + structural
        K_aero = q * [2 * c * a * cL * sL * (1/4 - (2 * xA * sL) / (3 * s0) + (xA^2 * sL^2) / (2 * s0^2)), ...
                      c * a * cL^2 * (s0/4 - (2 * xA * sL) / 3 + (xA^2 * sL^2) / (2 * s0));
                     -2 * c * a * xA * cL^2 * sL * (1/3 - (xA * sL) / (2 * s0)), ...
                     -c * a * xA * cL^3 * (s0/3 - (xA * sL) / 2)];
        K_eff = K_aero + E;

        % Divergence indicator
        detK(iV, iL) = det(K_eff);

        % State-space matrix (4x4) and eigenvalues sorted by |Im|
        Mat = [zeros(2), eye(2); -(A \ K_eff), -(A \ C_eff)];
        lambda = eig(Mat);
        [~, ord] = sort(abs(imag(lambda)));
        lambda = lambda(ord);

        freq(:, iV, iL) = abs(imag(lambda)) / (2 * pi);
        damp(:, iV, iL) = -100 * real(lambda) ./ abs(lambda);
    end
end

%% Mode tracking: match each mode to the nearest frequency at the previous speed
for iL = 1 : nL
    for iV = 2 : nV
        fprev = freq(:, iV-1, iL);
        fcur  = freq(:, iV,   iL);
        dcur  = damp(:, iV,   iL);
        perm  = zeros(nM, 1);
        used  = false(nM, 1);
        for jj = 1 : nM
            dist = abs(fcur - fprev(jj));
            dist(used) = Inf;
            [~, k] = min(dist);
            perm(jj) = k;
            used(k) = true;
        end
        freq(:, iV, iL) = fcur(perm);
        damp(:, iV, iL) = dcur(perm);
    end
end

%% Critical speeds
Vdiv = NaN(1, nL);
Vflu = NaN(1, nL);
for iL = 1 : nL
    % Divergence: first sign change of det(K_eff), linearly interpolated
    dk = detK(:, iL);
    id = find(dk(1:end-1) .* dk(2:end) < 0, 1);
    if ~isempty(id)
        Vdiv(iL) = Vel(id) - dk(id) * (Vel(id+1) - Vel(id)) / (dk(id+1) - dk(id));
    end

    % Flutter: first speed where the damping of an oscillatory mode becomes <= 0
    Vf = NaN;
    for jj = 1 : nM
        f = freq(jj, :, iL);
        z = damp(jj, :, iL);
        k = find(z(1:end-1) > 0 & z(2:end) <= 0 & ...
                 f(1:end-1) > 0.1 & f(2:end) > 0.1, 1);
        if ~isempty(k)
            Vf = min(Vf, Vel(k + 1));
        end
    end

    % Accept flutter only if it occurs below divergence
    if ~isnan(Vf) && (isnan(Vdiv(iL)) || Vf < Vdiv(iL))
        Vflu(iL) = Vf;
    end
end

%% Summary table
fprintf('\n%8s %14s %14s\n', 'Lambda', 'V_div [m/s]', 'V_flu [m/s]');
for iL = 1 : nL
    fprintf('%8g %14.2f %14.2f\n', Lam(iL), Vdiv(iL), Vflu(iL));
end
fprintf('NaN = not reached below the speed limit (or flutter above divergence, rejected).\n');

%% PLOT 1: frequency vs speed
cols = lines(nL);
figure; hold on; grid on;
h = gobjects(nL, 1);
for iL = 1 : nL
    for jj = 1 : nM
        hp = plot(Vel, freq(jj, :, iL), '-', 'Color', cols(iL, :), 'LineWidth', 1.2);
        if jj == 1
            h(iL) = hp;
        end
    end
end
xlabel('Speed V [m/s]');
ylabel('Frequency [Hz]');
title('Frequency vs speed (2-DOF)');
legend(h, arrayfun(@(x) sprintf('\\Lambda = %g deg', x), Lam, 'UniformOutput', false), ...
       'Location', 'eastoutside');
hold off;

%% PLOT 2: damping ratio vs speed
figure; hold on; grid on;
h = gobjects(nL, 1);
for iL = 1 : nL
    for jj = 1 : nM
        hp = plot(Vel, damp(jj, :, iL), '-', 'Color', cols(iL, :), 'LineWidth', 1.2);
        if jj == 1
            h(iL) = hp;
        end
    end
end
yline(0, 'k--');
xlabel('Speed V [m/s]');
ylabel('Damping ratio [%]');
title('Damping ratio vs speed (2-DOF)');
legend(h, arrayfun(@(x) sprintf('\\Lambda = %g deg', x), Lam, 'UniformOutput', false), ...
       'Location', 'eastoutside');
hold off;

%% PLOT 3: critical speeds vs sweep angle
figure; hold on; grid on;
plot(Lam, Vdiv, 'o-', 'LineWidth', 1.4);
plot(Lam, Vflu, 's-', 'LineWidth', 1.4);
xlabel('Sweep angle \Lambda [deg]');
ylabel('Speed [m/s]');
title('Critical speeds vs sweep (2-DOF)');
legend('Divergence', 'Flutter (accepted)', 'Location', 'best');
hold off;