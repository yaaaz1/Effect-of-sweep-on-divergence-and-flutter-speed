%% SWEPT-WING 3-DOF MODEL: frequency, damping, divergence and flutter vs speed
% Generalized coordinates: q1 = bending phi1 = xi^2, q2 = bending phi2 = xi^3,
%                          q3 = torsion psi = xi, with xi = y0/s0.
% Frequency and damping vs speed for sweep angles Lam, plus divergence and flutter speeds.
% Matrices: book eq. 10.8-10.10, 10.14 (unswept damping) and eq. 7.44 (aero stiffness with sweep).
% Convention: s = projected semi-span (fixed), s0 = s/cos(Lam) (structural length).
% Aero damping and stiffness use prefactor s.
% ASSUMPTION: the unswept damping form (eq. 10.14) is used for all Lam.
% Divergence: first sign change of det(K_eff).
% Flutter: first speed where the damping of an oscillatory mode (f > 0.1 Hz) becomes <= 0,
% accepted only if below the divergence speed.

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
nM  = 6;            % 3 DOF -> 6 eigenvalues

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

    % Inertia matrix
    a11 = m * s0 * c / 5;
    a12 = m * c * s0 / 6;
    a13 = m * (s0 / 4) * (c^2 / 2 - c * xf);
    a22 = m * c * s0 / 7;
    a23 = m * (s0 / 5) * (c^2 / 2 - c * xf);
    a33 = m * (s0 / 3) * (c^3 / 3 - c^2 * xf + xf^2 * c);
    A = [a11, a12, a13; a12, a22, a23; a13, a23, a33];

    % Structural stiffness matrix
    E = [4 * EI / s0^3, 6 * EI / s0^3, 0;
         6 * EI / s0^3, 12 * EI / s0^3, 0;
         0, 0, GJ / s0];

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

    % Strip-theory integrals in xi = y0/s0 (dy = cL*dy0 = s*dxi)
    aX = xA * sL / s0;   % shifted position of the aerodynamic centre
    % dz_B/dq_j  (position of the strip reference point)
    Zf = {@(x) (x - aX).^2, @(x) (x - aX).^3, @(x) -xA * cL * (x - aX)};
    % dalpha/dq_k  (static incidence, with sweep)
    Akf = {@(x) 2 * sL * x / s0, @(x) 3 * sL * x.^2 / s0, @(x) cL * x};
    % dalpha_dot/dq_dot_k  (dynamic incidence, unswept form)
    Avf = {@(x) x.^2, @(x) x.^3, @(x) 0 * x};

    Kint = zeros(3);
    Cint = zeros(3);
    for j = 1 : 3
        for k = 1 : 3
            Kint(j,k) = integral(@(x) Akf{k}(x) .* Zf{j}(x), 0, 1);
            Cint(j,k) = integral(@(x) Avf{k}(x) .* Zf{j}(x), 0, 1);
        end
    end

    for iV = 1 : nV
        V = Vel(iV);
        q = 0.5 * rho * V^2;    % dynamic pressure
        p = rho * V;

        % Aerodynamic stiffness and damping, prefactor s
        K_aero = q * c * a * s * Kint;
        C_aero = 0.5 * p * c * a * s * Cint;
        C_aero(3,3) = C_aero(3,3) - (p * c^3 * s * Mthetadot) / 24;   % pitch-rate term

        % Effective matrices
        C_eff = C_aero + alpha * A + beta * E;
        K_eff = K_aero + E;

        % Divergence indicator (normalised by det(E), sign is what matters)
        detK(iV, iL) = det(K_eff) / det(E);

        % State-space matrix (6x6) and eigenvalues sorted by |Im|
        Mat = [zeros(3), eye(3); -(A \ K_eff), -(A \ C_eff)];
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
title('Frequency vs speed (3-DOF)');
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
title('Damping ratio vs speed (3-DOF)');
legend(h, arrayfun(@(x) sprintf('\\Lambda = %g deg', x), Lam, 'UniformOutput', false), ...
       'Location', 'eastoutside');
hold off;

%% PLOT 3: critical speeds vs sweep angle
figure; hold on; grid on;
plot(Lam, Vdiv, 'o-', 'LineWidth', 1.4);
plot(Lam, Vflu, 's-', 'LineWidth', 1.4);
xlabel('Sweep angle \Lambda [deg]');
ylabel('Speed [m/s]');
title('Critical speeds vs sweep (3-DOF)');
legend('Divergence', 'Flutter (accepted)', 'Location', 'best');
hold off;
