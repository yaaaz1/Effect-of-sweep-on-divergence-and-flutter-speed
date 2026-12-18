%% STRAIGHT-WING 2-DOF BINARY MODEL: frequency and damping ratio vs speed 
% Matrices: book eq. 10.8-10.10, 10.14 (unswept damping) and eq. 7.42-7.44 at Lambda = 0.
% Straight wing: s = s0 (no sweep), all terms use the semi-span s.
% ASSUMPTION: unsteady damping only through Mthetadot = -1.2 (book eq. 10.14).

clear; clc; close all

%% System parameters
d1 = 6;             % last digit
d2 = 4;             % second-last digit
d3 = 3;             % third-last digit

s  = 7.5;           % semi-span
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
nM  = 4;            % 2 DOF -> 4 eigenvalues

%% Matrices (straight wing, s0 = s)
s0 = s;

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

%% Arrays
freq = NaN(nM, nV);
damp = NaN(nM, nV);

%% Loop over speed
for iV = 1 : nV
    V = Vel(iV);
    q = 0.5 * rho * V^2;    % dynamic pressure
    p = rho * V;

    % Aerodynamic damping (book eq. 10.14) + structural damping
    C_eff = p * [(c * s * a) / 10, 0; ...
                 -(c^2 * s * e * a) / 8, -(c^3 * s * Mthetadot) / 24] ...
            + alpha * A + beta * E;

    % Aerodynamic stiffness (book eq. 7.42-7.44, Lambda = 0) + structural
    K_aero = q * [c * a / 2, c * a * s / 4; ...
                  -2 * c * a * xA / 3, -c * a * xA * s / 3];
    K_eff = K_aero + E;

    % State-space matrix (4x4) and eigenvalues sorted by |Im|
    Mat = [zeros(2), eye(2); -(A \ K_eff), -(A \ C_eff)];
    lambda = eig(Mat);
    [~, ord] = sort(abs(imag(lambda)));
    lambda = lambda(ord);

    freq(:, iV) = abs(imag(lambda)) / (2 * pi);
    damp(:, iV) = -100 * real(lambda) ./ abs(lambda);
end

%% Mode tracking: match each mode to the nearest frequency at the previous speed
for iV = 2 : nV
    fprev = freq(:, iV-1);
    fcur  = freq(:, iV);
    dcur  = damp(:, iV);
    perm  = zeros(nM, 1);
    used  = false(nM, 1);
    for jj = 1 : nM
        dist = abs(fcur - fprev(jj));
        dist(used) = Inf;
        [~, k] = min(dist);
        perm(jj) = k;
        used(k) = true;
    end
    freq(:, iV) = fcur(perm);
    damp(:, iV) = dcur(perm);
end

%% PLOT 1: frequency vs speed
figure; hold on; grid on;
plot(Vel, freq', '-', 'LineWidth', 1.2);
xlabel('Speed V [m/s]');
ylabel('Frequency [Hz]');
title('Frequency vs speed (straight wing, 2-DOF)');
hold off;

%% PLOT 2: damping ratio vs speed
figure; hold on; grid on;
plot(Vel, damp', '-', 'LineWidth', 1.2);
yline(0, 'k--');
xlabel('Speed V [m/s]');
ylabel('Damping ratio [%]');
title('Damping ratio vs speed (straight wing, 2-DOF)');
hold off;
