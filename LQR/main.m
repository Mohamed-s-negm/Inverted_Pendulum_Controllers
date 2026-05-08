% 1. Specify the model name
model = 'sim_file';

% 2. Get the operating point (ensure it's at the upright position)
opspec = operspec(model); 
% Optional: Force the pendulum angle to be pi in the opspec if needed

% 3. Linearize
io = getlinio(model);
sys = linearize(model, io);

% 4. Extract A and B
[A, B, C, D] = ssdata(sys);

% 5. Design your K
Q = diag([1, 1, 10, 100]); 
R = 0.001;
K_new = lqr(A, B, Q, R);