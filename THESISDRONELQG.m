clear

%% Parameters
m = 1.2;                             % Mass [kg]
g = 9.81;                            % Gravity [m/s^2]
Jx = 0.02;                           % Moment of inertia X [kg*m^2]
Jy = 0.02;                           % Moment of inertia Y [kg*m^2]
Jz = 0.04;                           % Moment of inertia Z [kg*m^2]
l = 0.225;                           % Motor arm length [m]
Kt = 4.5e-6;                         % Thrust coefficient [N·m·s²]
Kd = 7.0e-8;                         % Drag coefficient [N·m·s²]
rho = 1.225;                         % Air density [kg/m³]
prop_diameter = 0.1;                 % Propeller diameter in meters [m]
Area = pi * (prop_diameter / 2)^2;   % Propeller disk area [m^2]

% Time 
tmax = 100; % Max time to stabilize
tau = 10; % Wind rising time 

% Constant disturbances
Fwind = 2; % Wind Force [N]
wind = transpose([0 0 0 0 0 0 Fwind/m 0 0 0 0 0]); % blowing along x
G = [zeros(8,1); -g; zeros(3,1)]; % gravity vector

%% Initial and Final conditions
X0 = zeros(12,1);  % Hover state
U0 = (g * m / 4) * ones(4,1);  % Hovering thrust per motor
Xtar = [-3; 2; 3; 0]; % Objective position for x, y, z and yaw

%% Define Symbolic Variables (for motion equations)
syms x y z phi theta psi dx dy dz p q r u1 u2 u3 u4 real
X = [x; y; z; phi; theta; psi; dx; dy; dz; p; q; r];  
U = [u1; u2; u3; u4];

%% Nonlinear Equations of Motion

f = [ dx;
      dy;
      dz;
      p;
      q;
      r;
      (u1 + u2 + u3 + u4) * (cos(phi) * sin(theta) * cos(psi) + sin(phi) * sin(psi)) / m;
      (u1 + u2 + u3 + u4) * (cos(phi) * sin(theta) * sin(psi) + sin(phi) * cos(psi)) / m;
      (u1 + u2 + u3 + u4) * (cos(phi) * cos(theta)) / m;
      ((u1 - u3) * l + q * r * (Jy - Jz)) / Jx;
      ((u2 - u4) * l + p * r * (Jz - Jx)) / Jy;
      ((Kd/Kt)*(-u1 + u2 - u3 + u4) + p * q * (Jx - Jy)) / Jz;];

%% Compute Jacobians for Linearize on the hoovering configuration

A_J = jacobian(f, X);
B_J = jacobian(f, U);
A = double(subs(A_J, [X; U], [X0; U0]));
B = double(subs(B_J, [X; U], [X0; U0]));

% Extract x, y, z and yaw to control them
Cr = [eye(3) zeros(3,9); zeros(1,5) 1, zeros(1,6)];
D = zeros(4);

Cs = [eye(6) zeros(6)]; % Sensor Output matrix, takes all positions and angles

sys = ss(A,B,Cr,D);

%% Design LQG Controller

% Linear Quadratic Estimator for Kalman Filter Gain

wm = 0.001; % measurement noise variace
wp = 0.0001; % process noise variance
Rn = 1 * eye(6) * wm; % measurement noise covariance matrix
Qn = 1 * eye(12)* wp; % process noise covariance matrix
Gn = eye(12); % process noise input matrix

L = lqe(A,Gn,Cs,Qn,Rn); % Linear Quadratic Estimator Function

%% LQG with integrator

% LQR Cost Matrices

Qe = blkdiag(diag([0,0,0,0,0,0,1,1,1,1,1,1]),diag([.5,.5,.5,.5]));
Re = 1 * diag([1,1,1,1]);

K = lqi(ss(A,B,Cr,D),Qe,Re); % Linear Quadratic Integrator Function

% It's the same as the LQR function but takes into account both the
% estimated states and the integrator output
