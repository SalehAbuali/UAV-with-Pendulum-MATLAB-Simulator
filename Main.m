%% -----------UAV Carrying a Suspended Load Simulator------------%
%--------- Saleh ABUALI, Gipsa-Lab, Grenoble INP - UGA
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% 0) Initialization
clc
clear
close all

%% I) Simulation Parameters (fixed N = 1)
global Ts m Kv g mL l N Air_fric

% Timing
Ts = 0.01 ;             % [s] Sample time 

% Drone Parameters
m  = 0.0785 ;           % [kg] Drone mass
g  = 9.81 ;             % [m.s-2] Gravity acceleration
Kv = 0.00887 ;          % [-] UAV friction coefficient

% Load/Cable Parameters
mL       = 0.0155 ;     % [kg] Payload mass
l        = 1 ;          % [m] Cable length 
N        = 1 ;          % Number of UAVs (fixed)
Air_fric = 0.01;        % [-] Load air-friction coefficient

GLOBAL_PARAMETERS = [Ts m g Kv mL l N Air_fric] ;

%% II) Initial Conditions & Derived Quantities
Take_off_delay = 0.1;           % [s] Controller start delay
XL0 = [0; 0; 0];                % Load initial position (must respect cable)
Teq = (m + mL/N)*g;             % [N] Equilibrium thrust for the UAV
J   = diag(ones(1,3));          % Load inertia matrix (placeholder)

% Allocate and set initial UAV pose (3xN) directly above load
X_ref = zeros(3, N);            
X_0   = zeros(3, N);            

X_ref(:,1) = XL0 + [0; 0; l];   % cable vertical at start
X_0   (:,1) = X_ref(:,1);

%% III) Control References (6xN)
% States: [x; y; z; vx; vy; vz]
X_tf = zeros(6, N);     % take-off step
X_x  = zeros(6, N);     % x step
X_y  = zeros(6, N);     % y step
X_xy = zeros(6, N);     % x & y step

tof = 0.5;              % [m] take-off step size
xs  = 0.5;              % [m] x step size
ys  = 0.5;              % [m] y step size

% N = 1, but keep the loop to preserve indexing pattern
for n = 1:N
    X_tf(:,n) = [ X_ref(1,n);      X_ref(2,n);      X_ref(3,n)+tof; 0;0;0 ];
    X_x (:,n) = [ X_ref(1,n)+xs;   X_ref(2,n);      X_ref(3,n)+tof; 0;0;0 ];
    X_y (:,n) = [ X_ref(1,n);      X_ref(2,n)+ys;   X_ref(3,n)+tof; 0;0;0 ];
    X_xy(:,n) = [ X_ref(1,n)+xs;   X_ref(2,n)+ys;   X_ref(3,n)+tof; 0;0;0 ];
end

%% IV) Parrot MAMBO Drone Model (simulation) parameters
% By: pierre susbielle, Gipsa-LAb
max_angle   = 0.22 ;
angle_sat   = 0.22 ;         % [rad] Saturation of theta and phi
delay       = 0.08 ;         % [s] Communication delay 
Tmin        = 0.4786 ;       % [N] Min thrust saturation
Tmax        = 1.5*1.0088 ;   % [N] Max thrust
error_m     = 1.05 ;         % [-] 5% mass/thrust calibration error
theta_biais = 0.00 ;         % [rad]
phi_biais   = 0.005 ;        % [rad]

variance_qualysis        = 1e-6 ;
variance_boucle_attitude = 1e-7  ;

% Thrust dynamics (discrete)
Ac_thrust   = [0.92] ;
Bc_thrust   = [0.04 1] ;
sysc_thrust = tf(Ac_thrust, Bc_thrust) ;
sysd_thrust = c2d(sysc_thrust, Ts) ;
B_thrust    = sysd_thrust.num ;  % numerator
A_thrust    = sysd_thrust.den ;  % denominator

% Control angles dynamics (theta/phi)
w_angles   = 10 ;
ksi_angles = 0.35 ;
K_angles   = 1 ;
Ac_angles  = [K_angles] ;
Bc_angles  = [ (1/w_angles^2)  2*ksi_angles/w_angles  1 ] ;
sysc_angles = tf(Ac_angles, Bc_angles) ;
sysd_angles = c2d(sysc_angles, Ts) ;
B_angles    = sysd_angles.num ;
A_angles    = sysd_angles.den ;

% Yaw dynamics
Ac_yaw   = [1] ;
Bc_yaw   = [0.4 1] ;
sysc_yaw = tf(Ac_yaw, Bc_yaw) ;
sysd_yaw = c2d(sysc_yaw, Ts) ;
B_yaw    = sysd_yaw.num ;
A_yaw    = sysd_yaw.den ;

%% V) PID Controller (final gains)
cT = 1.3529e-06 ;   % thrust coefficient [-]
cQ = 2.1113e-08 ;   % drag coefficient   [-]

t_int     = 10;
Kp_angles = 3.8 ;
Kd_angles = 2.5 ;
Ki_angles = -0.2 ;

Kp_thrust = 5.2 ;
Kd_thrust = 2.8 ;
Ki_thrust = -0.13 ; 

K_DI_int = [ Kp_angles 0 0  Kd_angles 0 0  Ki_angles 0 0 ;
             0 Kp_angles 0  0 Kd_angles 0  0 Ki_angles 0 ;
             0 0 Kp_thrust  0 0 Kd_thrust  0 0 Ki_thrust ];
