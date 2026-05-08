%% Inverted Pendulum: Equilibrium at PI, g = -10
clear all; close all; clc;

% --- 1. Parameters ---
M = 5; m = 1; L = 2; d = 1; 
g = -10; % As per your requirement

% --- 2. LQR Design ---
% Linearized around theta = pi
% Note: The signs here must match the Jacobian of your f(x) at theta = pi
A = [0 1 0 0; 
     0 -d/M -m*g/M 0; 
     0 0 0 1; 
     0 -d/(M*L) -(M+m)*g/(M*L) 0];
B = [0; 1/M; 0; 1/(M*L)];

Q = diag([1, 1, 10, 100]); 
R = 0.001;
K = lqr(A, B, Q, R);

% --- 3. Simulation Setup ---
% x0 = [x, x_dot, theta, theta_dot]
x0 = [0; 0; pi; 0.1]; % Start at PI with a small nudge
tspan = 0:0.01:5;

% --- 4. Solve ---
[t, x] = ode45(@(t, x) my_pendulum_ode(x, M, m, L, g, d, K), tspan, x0);

% --- 5. Post-Process Control Force ---
u_plot = zeros(length(t), 1);
for i = 1:length(t)
    % The K matrix expects the error from equilibrium.
    % Since equilibrium is PI, error is (x(3) - pi)
    state_error = [x(i,1); x(i,2); x(i,3) - pi; x(i,4)];
    u_plot(i) = -K * state_error; 
end

% --- 6. Plotting ---
figure('Color', 'w');
subplot(2,1,1);
plot(t, x(:,3), 'r', 'LineWidth', 2);
line([0 t(end)], [pi pi], 'Color', 'k', 'LineStyle', '--');
grid on; ylabel('\theta (rad)'); title('Theta Response (Goal = \pi)');

subplot(2,1,2);
plot(t, u_plot, 'b', 'LineWidth', 2);
grid on; ylabel('Force (N)'); xlabel('Time (s)'); title('Control Force (u)');

% --- Nonlinear Equations f(x) ---
function dxdt = my_pendulum_ode(x, M, m, L, g, d, K)
    x1 = x(1); x2 = x(2); x3 = x(3); x4 = x(4);
    
    % Control: Target is x3 = pi
    u = -K * [x1; x2; x3 - pi; x4];
    
    % Your provided Nonlinear Equations
    den = (M + m - m * cos(x3)^2);
    
    % x'_2
    x2_dot = (u - d*x2 + m*L*(x4^2)*sin(x3) - m*g*sin(x3)*cos(x3)) / den;
    
    % x'_4
    x4_dot = ((M+m)*g*sin(x3) - d*x2*cos(x3) - u*cos(x3) - m*L*(x4^2)*sin(x3)*cos(x3) + m*g*sin(x3)*cos(x3)^2) / (L * den);
    
    dxdt = [x2; x2_dot; x4; x4_dot];
end