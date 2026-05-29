%% =========================================================================
%  TWO-TANK CLOSED-LOOP SIMULINK MODEL — FINAL FIXED VERSION
%  Uses ONLY basic blocks (Gain, Sum, Integrator) — no State Space block
%  Works in ALL MATLAB versions
%  =========================================================================
%  HOW TO RUN:  >> two_tank_simulink_FINAL   then press green PLAY button
%  SCOPES:
%    Scope_Stability       — h1(t) and h2(t)        [STABILITY]
%    Scope_Controllability — reference r vs output y [CONTROLLABILITY]
%    Scope_Observability   — true h1 vs est. h1-hat  [OBSERVABILITY]
% =========================================================================
clc; clear; close all;

%% --- System Parameters ---
A1=1.0; A2=1.0; k12=0.5; k2=0.3;
A  = [-k12/A1, k12/A1; k12/A2, -(k12+k2)/A2];
B  = [1/A1; 0];
Cs = [0, 0.3];

% Pole placement
K     = place(A, B, [-2, -3]);
L_obs = place(A', Cs', [-4, -5])';

a11=A(1,1); a12=A(1,2); a21=A(2,1); a22=A(2,2);
b1=B(1);
K1=K(1); K2=K(2);
L1=L_obs(1); L2=L_obs(2);

fprintf('K  = [%.4f, %.4f]\n', K1, K2);
fprintf('L  = [%.4f; %.4f]\n\n', L1, L2);

%% --- Create Model ---
mdl = 'TwoTankFinal';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl);
open_system(mdl);

%% =========================================================================
%  STEP REFERENCE
% =========================================================================
add_block('simulink/Sources/Step',[mdl '/Step_r'],'Position',[30,163,80,197]);
try
    set_param([mdl '/Step_r'],'Time','0','Before','0','After','1');
catch
    try; set_param([mdl '/Step_r'],'StepTime','0','InitialValue','0','FinalValue','1');
    catch; warning('Set Step block manually: Time=0, After=1'); end
end

%% =========================================================================
%  CONTROLLER:  u = r - K1*z1_hat - K2*z2_hat
% =========================================================================
add_block('simulink/Math Operations/Sum',[mdl '/Sum_ctrl'],'Position',[140,157,175,193]);
set_param([mdl '/Sum_ctrl'],'Inputs','+--');

add_block('simulink/Math Operations/Gain',[mdl '/K1_gain'],'Position',[140,310,200,344]);
set_param([mdl '/K1_gain'],'Gain',num2str(K1));

add_block('simulink/Math Operations/Gain',[mdl '/K2_gain'],'Position',[140,354,200,388]);
set_param([mdl '/K2_gain'],'Gain',num2str(K2));

%% =========================================================================
%  PLANT — Individual blocks
%  Tank 1: dx1/dt = a11*x1 + a12*x2 + b1*u
%  Tank 2: dx2/dt = a21*x1 + a22*x2
%  y      = 0.3*x2
% =========================================================================
add_block('simulink/Math Operations/Gain',[mdl '/P_b1'],'Position',[215,158,270,192]);
set_param([mdl '/P_b1'],'Gain',num2str(b1));

add_block('simulink/Math Operations/Sum',[mdl '/P_Sum1'],'Position',[300,147,340,203]);
set_param([mdl '/P_Sum1'],'Inputs','+++');

add_block('simulink/Continuous/Integrator',[mdl '/P_Int1'],'Position',[370,158,420,192]);
set_param([mdl '/P_Int1'],'InitialCondition','0');

add_block('simulink/Math Operations/Gain',[mdl '/P_a11'],'Position',[370,218,420,252]);
set_param([mdl '/P_a11'],'Gain',num2str(a11));

add_block('simulink/Math Operations/Gain',[mdl '/P_a12'],'Position',[370,80,420,114]);
set_param([mdl '/P_a12'],'Gain',num2str(a12));

add_block('simulink/Math Operations/Gain',[mdl '/P_a21'],'Position',[460,158,515,192]);
set_param([mdl '/P_a21'],'Gain',num2str(a21));

add_block('simulink/Math Operations/Sum',[mdl '/P_Sum2'],'Position',[545,148,585,202]);
set_param([mdl '/P_Sum2'],'Inputs','++');

add_block('simulink/Continuous/Integrator',[mdl '/P_Int2'],'Position',[615,158,665,192]);
set_param([mdl '/P_Int2'],'InitialCondition','0');

add_block('simulink/Math Operations/Gain',[mdl '/P_a22'],'Position',[615,218,665,252]);
set_param([mdl '/P_a22'],'Gain',num2str(a22));

add_block('simulink/Math Operations/Gain',[mdl '/Sensor'],'Position',[700,158,755,192]);
set_param([mdl '/Sensor'],'Gain',num2str(Cs(2)));

%% =========================================================================
%  OBSERVER — Individual blocks
%  dz1/dt = a11*z1 + a12*z2 + b1*u + L1*e
%  dz2/dt = a21*z1 + a22*z2          + L2*e
%  yhat   = 0.3*z2
%  e      = y - yhat
% =========================================================================
add_block('simulink/Math Operations/Sum',[mdl '/Obs_e'],'Position',[300,440,340,490]);
set_param([mdl '/Obs_e'],'Inputs','+-');

add_block('simulink/Math Operations/Gain',[mdl '/Obs_Cz'],'Position',[700,503,755,537]);
set_param([mdl '/Obs_Cz'],'Gain',num2str(Cs(2)));

add_block('simulink/Math Operations/Gain',[mdl '/Obs_L1'],'Position',[370,428,420,462]);
set_param([mdl '/Obs_L1'],'Gain',num2str(L1));

add_block('simulink/Math Operations/Gain',[mdl '/Obs_L2'],'Position',[370,473,420,507]);
set_param([mdl '/Obs_L2'],'Gain',num2str(L2));

add_block('simulink/Math Operations/Gain',[mdl '/Obs_b1'],'Position',[215,418,270,452]);
set_param([mdl '/Obs_b1'],'Gain',num2str(b1));

% Observer Tank 1 sum: b1*u + L1*e + a11*z1 + a12*z2
add_block('simulink/Math Operations/Sum',[mdl '/Obs_Sum1'],'Position',[450,408,490,472]);
set_param([mdl '/Obs_Sum1'],'Inputs','++++');

add_block('simulink/Continuous/Integrator',[mdl '/Obs_Int1'],'Position',[520,418,570,452]);
set_param([mdl '/Obs_Int1'],'InitialCondition','0');

add_block('simulink/Math Operations/Gain',[mdl '/Obs_a11'],'Position',[520,478,570,512]);
set_param([mdl '/Obs_a11'],'Gain',num2str(a11));

add_block('simulink/Math Operations/Gain',[mdl '/Obs_a12'],'Position',[520,358,570,392]);
set_param([mdl '/Obs_a12'],'Gain',num2str(a12));

% Observer Tank 2 sum: a21*z1 + a22*z2 + L2*e
add_block('simulink/Math Operations/Gain',[mdl '/Obs_a21'],'Position',[600,418,650,452]);
set_param([mdl '/Obs_a21'],'Gain',num2str(a21));

add_block('simulink/Math Operations/Sum',[mdl '/Obs_Sum2'],'Position',[680,408,720,472]);
set_param([mdl '/Obs_Sum2'],'Inputs','+++');

add_block('simulink/Continuous/Integrator',[mdl '/Obs_Int2'],'Position',[750,418,800,452]);
set_param([mdl '/Obs_Int2'],'InitialCondition','0');

add_block('simulink/Math Operations/Gain',[mdl '/Obs_a22'],'Position',[750,478,800,512]);
set_param([mdl '/Obs_a22'],'Gain',num2str(a22));

%% =========================================================================
%  SCOPES
% =========================================================================
add_block('simulink/Sinks/Scope',[mdl '/Scope_Stability'],'Position',[870,88,920,132]);
set_param([mdl '/Scope_Stability'],'NumInputPorts','2');

add_block('simulink/Sinks/Scope',[mdl '/Scope_Controllability'],'Position',[870,163,920,207]);
set_param([mdl '/Scope_Controllability'],'NumInputPorts','2');

add_block('simulink/Sinks/Scope',[mdl '/Scope_Observability'],'Position',[870,238,920,282]);
set_param([mdl '/Scope_Observability'],'NumInputPorts','2');

%% =========================================================================
%  WIRE ALL CONNECTIONS
% =========================================================================

%% --- Controller ---
add_line(mdl,'Step_r/1',   'Sum_ctrl/1');          % r  → Sum(+)
add_line(mdl,'K1_gain/1',  'Sum_ctrl/2');          % K1*z1 → Sum(-)
add_line(mdl,'K2_gain/1',  'Sum_ctrl/3');          % K2*z2 → Sum(-)

%% --- u signal to plant and observer ---
add_line(mdl,'Sum_ctrl/1', 'P_b1/1');              % u → plant gain b1
add_line(mdl,'Sum_ctrl/1', 'Obs_b1/1');            % u → observer gain b1

%% --- Plant Tank 1 ---
add_line(mdl,'P_b1/1',     'P_Sum1/1');            % b1*u → Sum1 port1
add_line(mdl,'P_Sum1/1',   'P_Int1/1');            % Sum1 → Integrator1
add_line(mdl,'P_Int1/1',   'P_a11/1');             % x1 → a11 (feedback)
add_line(mdl,'P_a11/1',    'P_Sum1/2');            % a11*x1 → Sum1 port2
add_line(mdl,'P_Int1/1',   'P_a21/1');             % x1 → a21 (to tank2)
add_line(mdl,'P_a21/1',    'P_Sum2/1');            % a21*x1 → Sum2 port1

%% --- Plant Tank 2 ---
add_line(mdl,'P_Sum2/1',   'P_Int2/1');            % Sum2 → Integrator2
add_line(mdl,'P_Int2/1',   'P_a22/1');             % x2 → a22 (feedback)
add_line(mdl,'P_a22/1',    'P_Sum2/2');            % a22*x2 → Sum2 port2
add_line(mdl,'P_Int2/1',   'P_a12/1');             % x2 → a12 (cross to tank1)
add_line(mdl,'P_a12/1',    'P_Sum1/3');            % a12*x2 → Sum1 port3
add_line(mdl,'P_Int2/1',   'Sensor/1');            % x2 → Sensor (y=0.3x2)

%% --- Observer error ---
add_line(mdl,'Sensor/1',   'Obs_e/1');             % y → error sum (+)
add_line(mdl,'Obs_Cz/1',   'Obs_e/2');             % yhat → error sum (-)
add_line(mdl,'Obs_e/1',    'Obs_L1/1');            % e → L1
add_line(mdl,'Obs_e/1',    'Obs_L2/1');            % e → L2

%% --- Observer Tank 1 ---
add_line(mdl,'Obs_b1/1',   'Obs_Sum1/1');          % b1*u → OSum1 port1
add_line(mdl,'Obs_L1/1',   'Obs_Sum1/2');          % L1*e → OSum1 port2
add_line(mdl,'Obs_Sum1/1', 'Obs_Int1/1');          % OSum1 → OInt1
add_line(mdl,'Obs_Int1/1', 'Obs_a11/1');           % z1 → a11 (feedback)
add_line(mdl,'Obs_a11/1',  'Obs_Sum1/3');          % a11*z1 → OSum1 port3
add_line(mdl,'Obs_Int1/1', 'Obs_a21/1');           % z1 → a21 (to tank2 obs)
add_line(mdl,'Obs_a21/1',  'Obs_Sum2/1');          % a21*z1 → OSum2 port1

%% --- Observer Tank 2 ---
add_line(mdl,'Obs_Sum2/1', 'Obs_Int2/1');          % OSum2 → OInt2
add_line(mdl,'Obs_Int2/1', 'Obs_a22/1');           % z2 → a22 (feedback)
add_line(mdl,'Obs_a22/1',  'Obs_Sum2/2');          % a22*z2 → OSum2 port2
add_line(mdl,'Obs_L2/1',   'Obs_Sum2/3');          % L2*e → OSum2 port3
add_line(mdl,'Obs_Int2/1', 'Obs_a12/1');           % z2 → a12 (cross to z1 obs)
add_line(mdl,'Obs_a12/1',  'Obs_Sum1/4');          % a12*z2 → OSum1 port4
add_line(mdl,'Obs_Int2/1', 'Obs_Cz/1');            % z2 → yhat (0.3*z2)

%% --- Controller feedback from observer ---
add_line(mdl,'Obs_Int1/1', 'K1_gain/1');           % z1_hat → K1
add_line(mdl,'Obs_Int2/1', 'K2_gain/1');           % z2_hat → K2

%% --- Scopes ---
add_line(mdl,'P_Int1/1',   'Scope_Stability/1');   % h1 → Stability ch1
add_line(mdl,'P_Int2/1',   'Scope_Stability/2');   % h2 → Stability ch2
add_line(mdl,'Step_r/1',   'Scope_Controllability/1'); % r → Ctrl ch1
add_line(mdl,'Sensor/1',   'Scope_Controllability/2'); % y → Ctrl ch2
add_line(mdl,'P_Int1/1',   'Scope_Observability/1'); % true h1 → Obs ch1
add_line(mdl,'Obs_Int1/1', 'Scope_Observability/2'); % h1_hat → Obs ch2

%% --- Simulation Settings ---
set_param(mdl,'StopTime','20','Solver','ode45','MaxStep','0.05');

%% --- Arrange and Save ---
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl);

fprintf('=================================================================\n');
fprintf('  MODEL "%s" READY!\n\n', mdl);
fprintf('  PRESS PLAY (Stop Time = 20 s), then:\n');
fprintf('  Scope_Stability      -> h1 and h2 settle = STABILITY\n');
fprintf('  Scope_Controllability-> y tracks r = 1   = CONTROLLABILITY\n');
fprintf('  Scope_Observability  -> h1_hat = true h1  = OBSERVABILITY\n');
fprintf('=================================================================\n');

open_system([mdl '/Scope_Stability']);
open_system([mdl '/Scope_Controllability']);
open_system([mdl '/Scope_Observability']);
