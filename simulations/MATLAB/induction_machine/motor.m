%% Motor parameters
% PLACEHOLDERS, not the LCM motor. Replace with values from the no-load,
% locked-rotor and DC tests. Per phase, star; rotor referred to stator.
P      = 4;          % number of poles
f      = 50;         % supply frequency [Hz]
V_LL   = 380;        % line-to-line RMS voltage [V]
P_rated = 1.1e3;     % rated output power [W]
n_rated = 1430;      % approx. rated speed [rpm]

Rs  = 6.5;           % stator resistance [Ohm]
Rr  = 4.8;           % rotor resistance [Ohm]
Lls = 0.022;         % stator leakage inductance [H]
Llr = 0.022;         % rotor leakage inductance [H]
Lm  = 0.42;          % magnetizing inductance [H]

J   = 0.0045;        % rotor + load inertia [kg m^2]
Bf  = 0.0008;        % viscous friction [N m s]

%% Derived quantities
% Inductances
Ls = Lls + Lm;                 % total stator self-inductance [H]
Lr = Llr + Lm;                 % total rotor self-inductance [H]
kr = Lm / Lr;                  % rotor coupling factor [-]

% Coupling and time constants
sigma = 1 - Lm^2 / (Ls*Lr);    % leakage coefficient [-]
tau_r = Lr / Rr;               % rotor time constant (slow mode) [s]
gamma = Rs/(sigma*Ls) + Rr*Lm^2/(sigma*Ls*Lr^2);   % stator current decay rate (fast mode) [1/s]

% Electrical and operating point
w_s     = 2*pi*f;                        % supply angular frequency [rad/s]
n_s     = 120*f / P;                     % synchronous speed [rpm]
s_rated = (n_s - n_rated) / n_s;         % rated slip [-]
T_rated = P_rated / (n_rated*2*pi/60);   % rated torque [N m]
V_ph    = V_LL*sqrt(2)/sqrt(3);          % peak phase voltage [V]

%% Healthy machine state-space matrices (x = [isa; isb; psira; psirb])
% dx/dt = (A0 + wr*A1)*x + B*vs,   is = C*x
% wr = electrical rotor speed = (P/2)*wm, computed in Simulink.
I2   = eye(2);
Z2   = zeros(2);
Jrot = [0 -1; 1 0];            % 90 deg rotation (the "j" of complex notation)

A0 = [ -gamma*I2,       Lm/(sigma*Ls*Lr*tau_r)*I2 ;
       (Lm/tau_r)*I2,   -(1/tau_r)*I2            ];
A1 = [ Z2,  -Lm/(sigma*Ls*Lr)*Jrot ;
       Z2,   Jrot                  ];
B  = [ 1/(sigma*Ls)*I2 ; Z2 ];
C  = [ I2, Z2 ];

% Torque: Te = K_T*(psira*isb - psirb*isa)
K_T = (3/2)*(P/2)*kr;

%% Clarke transform (amplitude-invariant)
T_clarke     = (2/3)*[1  -1/2      -1/2 ;
                      0   sqrt(3)/2 -sqrt(3)/2];  
T_clarke_inv = [ 1          0 ;
                -1/2   sqrt(3)/2 ;
                -1/2  -sqrt(3)/2 ];                  

%% Supply
% va = k_a*V_ph*cos(w_s*t + phi_a), etc. Change k/phi to test unbalance.
k_abc   = [1 1 1];                 % per-phase amplitude scale [-]
phi_abc = [0 -2*pi/3 2*pi/3];      % per-phase angle [rad]

%% Load
t_load  = 0.6;                     % load step time [s]
TL_pu   = 1.0;                     % load step size [p.u. of T_rated]
TL_step = TL_pu * T_rated;         % load torque after the step [N m]

%% Simulation settings
t_stop  = 1.2;                     % stop time [s]
solver  = 'ode23tb';               % stiff solver (fast mode ~4 ms, slow ~92 ms)
max_dt  = 1e-4;                    % max step [s]
x0      = zeros(4,1);              % electrical initial state (standstill)
wm0     = 0;                       % initial mechanical speed [rad/s]

%% Observer: Luenberger, healthy model + output correction
% xh' = (A0 + wr*A1)*xh + B*vs + L(wr)*(is - C*xh),   residual r = is - C*xh
% Gain chosen so the observer poles are k_obs times the plant poles at every
% speed (complex form: l1 = (1-k)(a11+a22), l2 = -(k^2-1)(a11/c + a21) - l1/c,
% using a12 = -c*a22). The gain is affine in speed: L(wr) = L0 + wr*L1.
% Larger k_obs: faster convergence, but the observer also follows the fault
% more, so the fault shows up less in r.
k_obs = 1.5;                          % observer poles / plant poles [-]
c_obs = Lm/(sigma*Ls*Lr);
L0 = [ (k_obs-1)*(gamma + 1/tau_r)*I2 ;
      (-(k_obs^2-1)*(Lm/tau_r - gamma/c_obs) - (k_obs-1)*(gamma + 1/tau_r)/c_obs)*I2 ];
L1 = [ -(k_obs-1)*Jrot ;
        ((k_obs-1)/c_obs)*Jrot ];
xh0 = zeros(4,1);                     % observer initial state

%% Kalman gain (steady state, scheduled on speed)
% Plant with noise:  x' = A(wr)x + B(vs + nv) + w,   is = Cx + ni
% Continuous-time noise intensities (PSD). A white sequence with std sig
% sampled every Ts_n has PSD sig^2*Ts_n; this is also the "Noise power" of
% Simulink's Band-Limited White Noise block, so section 11 can inject
% exactly this noise. Practical case: replace sig_i, sig_v with measured values.
% L(wr) = P*C'/R from the algebraic Riccati equation at each speed of a grid,
% then fitted to L0 + wr*L1 so the observer blocks stay the same.
obs_gain = 'kalman';                  % 'kalman' or 'poles' (pole scaling above)
Ts_n   = 1e-4;                        % noise sample time [s]
sig_i  = 0.05;                        % current sensor noise std [A]
sig_v  = 1;                           % voltage sensor noise std [V]
q_i    = 1e-2;                        % model uncertainty, current eqs [A^2/s]
q_psi  = 1e-4;                        % model uncertainty, flux eqs [Wb^2/s]
R_kf   = sig_i^2*Ts_n*I2;                                  % measurement noise
Q_kf   = B*(sig_v^2*Ts_n*I2)*B.' + blkdiag(q_i*I2, q_psi*I2);  % process noise
wr_grid = linspace(0, 1.05*w_s, 22);  % electrical speed grid [rad/s]
L_tab  = zeros(4, 2, numel(wr_grid));
for n = 1:numel(wr_grid)
    L_tab(:,:,n) = lqe(A0 + wr_grid(n)*A1, eye(4), C, Q_kf, R_kf);
end
L0_kf = zeros(4,2); L1_kf = zeros(4,2);
for i = 1:4
    for j = 1:2
        pc = polyfit(wr_grid, squeeze(L_tab(i,j,:)).', 1);
        L1_kf(i,j) = pc(1); L0_kf(i,j) = pc(2);
    end
end
if strcmp(obs_gain, 'kalman')
    L0 = L0_kf; L1 = L1_kf;
end

%% Fault model, Tallam 2002
% ITSC on phase a: mu = shorted-turn fraction, Rf = fault resistance.
% With xt = [it_sa; it_sb; psira; psirb]
%   xt' = (A0 + wr*A1)*xt + B*vs,   Te = K_T*(psira*it_sb - psirb*it_sa)
mu = 0.0;                            % shorted-turn fraction [-]  (0 = healthy)
Rf = 1;                               % fault resistance [Ohm]
fault_on = mu > 0;
lam_f = 1 - 2*mu/3;
if fault_on
    a_f = -(mu*lam_f*Rs + Rf)/(mu*lam_f*Lls);   % fault-loop pole [1/s]
    b_f = 1/(lam_f*Lls);                        % input gain from vsa [A/(V s)]
else
    a_f = -1; b_f = 0;                          % i_f stays at 0
end
e_f  = (2/3)*mu*[1; 0];               % fault current seen in alpha-beta line currents
if0  = 0;                             % initial fault current [A]

%% Adaptive Luenberger observer (no speed sensor), Kubota 1993
Kp_w  = 15;                          % proportional gain [rad/s per (A*Wb)]
Ki_w  = 5e4;                          % integral gain [rad/s^2 per (A*Wb)]
wh0   = 0;                            % initial speed estimate [rad/s]

