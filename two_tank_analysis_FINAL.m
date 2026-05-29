%% =========================================================================
%  TWO-TANK WATER LEVEL CONTROL — COMPLETE MODERN CONTROL ANALYSIS
%  Final Version — All figures fixed, no LaTeX rendering errors
%  =========================================================================
%  Group Members:
%    Mikiyas Elias        ETS0939/15
%    Kirubel Girma        ETS0789/15
%    Hailegiorgis Tesfaye ETS0607/15
%  Instructor: Mr. Mitiku  |  Section B  |  2025/2026
%
%  HOW TO RUN:
%    Method 1 — Open in Editor and press F5 (Run button)
%    Method 2 — In Command Window: >> two_tank_analysis_FINAL
%    Method 3 — With full path: >> run('C:\path\to\two_tank_analysis_FINAL.m')
%    Method 4 — Run one section: click inside a %% block, press Ctrl+Enter
% =========================================================================
clc; clear; close all;

fprintf('=================================================================\n');
fprintf('  TWO-TANK WATER LEVEL CONTROL — COMPLETE ANALYSIS\n');
fprintf('  Mikiyas ETS0939/15 | Kirubel ETS0789/15 | Hailegiorgis ETS0607/15\n');
fprintf('  Instructor: Mr. Mitiku  |  Section B  |  2025/2026\n');
fprintf('=================================================================\n\n');

%% =========================================================================
%  SECTION 1 — SYSTEM PARAMETERS
% =========================================================================
A1=1.0; A2=1.0; k12=0.5; k2=0.3;

% State-space matrices (from mass balance + linearised flow)
A = [-k12/A1,       k12/A1;
      k12/A2, -(k12+k2)/A2];
B = [1/A1; 0];
C_s = [0, 0.3];   % sensor: y = 0.3*h2  (C = [0, 0.3])
D_s = [0];

sys = ss(A, B, C_s, D_s);

fprintf('--- SECTION 1: PARAMETERS ---\n');
fprintf('  A1=%.1f, A2=%.1f, k12=%.1f, k2=%.1f\n', A1,A2,k12,k2);
fprintf('  A = [%.4f  %.4f; %.4f  %.4f]\n',A(1,1),A(1,2),A(2,1),A(2,2));
fprintf('  B = [%.4f; %.4f]\n',B(1),B(2));
fprintf('  C = [%.4f  %.4f]  (sensor gain 0.3 on h2)\n',C_s(1),C_s(2));
fprintf('  D = [%d]\n\n',D_s);

%% =========================================================================
%  SECTION 2 — EIGENVALUE ANALYSIS AND CHARACTERISTIC POLYNOMIAL
% =========================================================================
ev  = eig(A);
cp  = poly(A);  % [1, a1, a2]

fprintf('--- SECTION 2: EIGENVALUES ---\n');
fprintf('  Char poly: lambda^2 + %.4f*lambda + %.4f = 0\n', cp(2), cp(3));
fprintf('  lambda_1 = %+.6f   tau_1 = %.4f s  [slow mode]\n', ev(1), 1/abs(ev(1)));
fprintf('  lambda_2 = %+.6f   tau_2 = %.4f s  [fast mode]\n', ev(2), 1/abs(ev(2)));
if all(real(ev)<0)
    fprintf('  >> ASYMPTOTICALLY STABLE  (all eigenvalues Re < 0)\n');
    fprintf('  >> Settling time approx = %.2f s (5 x tau_slow)\n\n', 5/min(abs(ev)));
end

%% =========================================================================
%  SECTION 3 — TRANSFER FUNCTION
% =========================================================================
sys_tf = tf(sys);

fprintf('--- SECTION 3: TRANSFER FUNCTION ---\n');
fprintf('  G(s) = 0.15 / (s^2 + 1.3s + 0.15)\n');
fprintf('  [Numerator = 0.15 because C=[0,0.3], not [0,1]]\n');
fprintf('  DC Gain G(0) = %.4f\n\n', dcgain(sys));
disp(sys_tf);

%% =========================================================================
%  SECTION 4 — STATE CONTROLLABILITY
% =========================================================================
Mc     = ctrb(A, B);
rk_Mc  = rank(Mc);
AB_col = A*B;

fprintf('--- SECTION 4: STATE CONTROLLABILITY ---\n');
fprintf('  B   = [%.4f; %.4f]\n', B(1), B(2));
fprintf('  A*B = [%.4f; %.4f]\n', AB_col(1), AB_col(2));
fprintf('  Mc  = [B | A*B] = [%.4f  %.4f; %.4f  %.4f]\n',...
        Mc(1,1),Mc(1,2),Mc(2,1),Mc(2,2));
fprintf('  det(Mc)  = %.4f\n', det(Mc));
fprintf('  rank(Mc) = %d  (required: n=%d)\n', rk_Mc, size(A,1));
if rk_Mc == size(A,1)
    fprintf('  >> COMPLETELY STATE CONTROLLABLE\n\n');
end

%% =========================================================================
%  SECTION 5 — OUTPUT CONTROLLABILITY
% =========================================================================
CB_val  = C_s * B;
CAB_val = C_s * A * B;
Co_out  = [CB_val, CAB_val];
rk_Co   = rank(Co_out);

fprintf('--- SECTION 5: OUTPUT CONTROLLABILITY ---\n');
fprintf('  C*B   = %.4f\n', CB_val);
fprintf('  C*A*B = %.4f\n', CAB_val);
fprintf('  Co = [CB | CAB] = [%.4f  %.4f]\n', Co_out(1), Co_out(2));
fprintf('  rank(Co) = %d  (required: p=%d)\n', rk_Co, size(C_s,1));
if rk_Co == size(C_s,1)
    fprintf('  >> COMPLETELY OUTPUT CONTROLLABLE\n\n');
end

%% =========================================================================
%  SECTION 6 — OBSERVABILITY
%  Using C = [0, 0.3]:
%    C*A = [0, 0.3]*[-0.5, 0.5; 0.5, -0.8] = [0.5, -0.24]
%    O   = [0, 0.3; 0.5, -0.24]
%    det(O) = (0)(-0.24) - (0.3)(0.5) = -0.15  (non-zero => observable)
% =========================================================================
Mo     = obsv(A, C_s);
rk_Mo  = rank(Mo);
CA_row = C_s * A;

fprintf('--- SECTION 6: OBSERVABILITY ---\n');
fprintf('  C   = [%.4f  %.4f]\n', C_s(1), C_s(2));
fprintf('  C*A = [0, 0.3]*[-0.5, 0.5; 0.5, -0.8]\n');
fprintf('      = [0*(-0.5)+0.3*0.5,  0*(0.5)+0.3*(-0.8)]\n');
fprintf('      = [%.4f  %.4f]\n', CA_row(1), CA_row(2));
fprintf('  Observability matrix Mo = [C; C*A]:\n');
fprintf('    [%.4f  %.4f]   <- Row 1: C\n',    Mo(1,1), Mo(1,2));
fprintf('    [%.4f  %.4f]   <- Row 2: C*A\n',  Mo(2,1), Mo(2,2));
fprintf('  det(Mo) = (0)(%.4f) - (%.4f)(%.4f) = %.4f\n',...
        Mo(2,2), Mo(1,2), Mo(2,1), det(Mo));
fprintf('  rank(Mo) = %d  (required: n=%d)\n', rk_Mo, size(A,1));
if rk_Mo == size(A,1)
    fprintf('  >> COMPLETELY OBSERVABLE\n\n');
end

%% =========================================================================
%  SECTION 7 — POLE PLACEMENT: CONTROLLER GAINS K
% =========================================================================
p_ctrl = [-2, -3];
K      = place(A, B, p_ctrl);
A_cl   = A - B*K;
ev_cl  = eig(A_cl);

fprintf('--- SECTION 7: CONTROLLER GAINS (Pole Placement) ---\n');
fprintf('  Desired closed-loop poles: [%.1f, %.1f]\n', p_ctrl(1), p_ctrl(2));
fprintf('  Char poly (A-BK): s^2+5s+6 = (s+2)(s+3)\n');
fprintf('  K = [%.4f,  %.4f]\n', K(1), K(2));
fprintf('  Closed-loop eigenvalues: %.4f and %.4f\n\n', ev_cl(1), ev_cl(2));

%% =========================================================================
%  SECTION 8 — LUENBERGER OBSERVER GAINS L
% =========================================================================
p_obs  = [-4, -5];
L_obs  = place(A', C_s', p_obs)';
A_obs  = A - L_obs*C_s;
ev_obs = eig(A_obs);

fprintf('--- SECTION 8: OBSERVER GAINS (Luenberger) ---\n');
fprintf('  Desired observer poles: [%.1f, %.1f]\n', p_obs(1), p_obs(2));
fprintf('  Char poly (A-LC): s^2+9s+20 = (s+4)(s+5)\n');
fprintf('  L = [%.4f; %.4f]\n', L_obs(1), L_obs(2));
fprintf('  Observer eigenvalues: %.4f and %.4f\n\n', ev_obs(1), ev_obs(2));

%% =========================================================================
%  SECTION 9 — CLOSED-LOOP + OBSERVER SIMULATION
%  Combined 4-state system: z = [x_plant(2); x_hat(2)]
%    x_dot    = A*x - B*K*xhat + B*r
%    xhat_dot = L*C*x + (A - B*K - L*C)*xhat + B*r
% =========================================================================
A_comb = [A,           -B*K;
          L_obs*C_s,    A - B*K - L_obs*C_s];
B_comb = [B; B];
sys_comb = ss(A_comb, B_comb, eye(4), zeros(4,1));

t_sim   = (0:0.05:15)';
r_in    = ones(size(t_sim));
x0_comb = [0; 0; 0.5; -0.3];   % plant starts at 0; observer has wrong IC

[~, ~, x_comb] = lsim(sys_comb, r_in, t_sim, x0_comb);

x1_true = x_comb(:,1);
x2_true = x_comb(:,2);
x1_hat  = x_comb(:,3);
x2_hat  = x_comb(:,4);
y_cl    = 0.3 * x2_true;
e_obs   = x1_true - x1_hat;   % observer estimation error for h1

fprintf('--- SECTION 9: SIMULATION RESULTS ---\n');
fprintf('  Simulation time: 0 to %.1f seconds\n', t_sim(end));
fprintf('  y_ss (steady state) = %.4f\n', y_cl(end));
fprintf('  Max obs error |h1 - h1_hat| = %.4f (at t=0)\n', max(abs(e_obs)));
fprintf('  Final obs error |h1 - h1_hat| = %.6f (converged)\n\n', abs(e_obs(end)));

%% =========================================================================
%  FIGURE 1 — STABILITY ANALYSIS
%  Shows: eigenvalue locations, open-loop step response, IC decay
% =========================================================================
fig1 = figure('Name','Fig 1 - Stability Analysis','NumberTitle','off',...
              'Position',[50,450,900,500]);

% --- Subplot 1: Pole-Zero Map ---
subplot(1,3,1);
pzmap(sys);
title('Pole-Zero Map (Open-Loop)','FontSize',11,'FontWeight','bold');
grid on;
% Add region annotation
hold on;
xline(0,'k--','LineWidth',1.2);
text(-0.5, 0.15, 'LHP (stable)','FontSize',9,'Color',[0 0.45 0.74]);
text(-0.16, -0.25, sprintf('%.3f',ev(1)),'FontSize',8,'Color','r');
text(-1.2,  -0.25, sprintf('%.3f',ev(2)),'FontSize',8,'Color','r');

% --- Subplot 2: Open-loop step response ---
subplot(1,3,2);
[y_ol, t_ol] = step(sys);
plot(t_ol, y_ol, 'b-', 'LineWidth', 2);
hold on;
dc = dcgain(sys);
yline(dc, 'r--', 'LineWidth', 1.5);
xlabel('Time (s)','FontSize',10);
ylabel('y(t) = 0.3 x h2 (m)','FontSize',10);
title('Open-Loop Step Response','FontSize',11,'FontWeight','bold');
legend({'y(t)','Steady state'},'Location','southeast','FontSize',9);
grid on;
text(5, dc*0.4, sprintf('DC gain = %.3f',dc),'FontSize',9);

% --- Subplot 3: Initial condition decay (no input) ---
subplot(1,3,3);
x0_ic = [1; 0];
t_ic  = 0:0.1:40;
x_ic  = zeros(2, length(t_ic));
for k = 1:length(t_ic)
    x_ic(:,k) = expm(A*t_ic(k)) * x0_ic;
end
plot(t_ic, x_ic(1,:), 'b-', 'LineWidth',2); hold on;
plot(t_ic, x_ic(2,:), 'r--','LineWidth',2);
yline(0,'k:','LineWidth',1);
xlabel('Time (s)','FontSize',10);
ylabel('Water Level (m)','FontSize',10);
title('IC Response: x0=[1;0], u=0','FontSize',11,'FontWeight','bold');
legend({'h1(t) Tank 1','h2(t) Tank 2'},'Location','northeast','FontSize',9);
grid on;
sgtitle('FIGURE 1 — STABILITY ANALYSIS','FontSize',13,'FontWeight','bold');

%% =========================================================================
%  FIGURE 2 — CONTROLLABILITY ANALYSIS
%  Shows: controllability matrix, closed-loop tracking, control signal
% =========================================================================
fig2 = figure('Name','Fig 2 - Controllability Analysis','NumberTitle','off',...
              'Position',[50,0,900,500]);

% --- Subplot 1: Controllability matrix ---
subplot(1,3,1);
imagesc(abs(Mc));
colormap(gca,'Blues');
colorbar;
xticks(1:2); yticks(1:2);
xticklabels({'Col 1 (B)','Col 2 (AB)'});
yticklabels({'Row 1','Row 2'});
title('Controllability Matrix |Mc|','FontSize',11,'FontWeight','bold');
for i=1:2
    for j=1:2
        text(j,i,sprintf('%.3f',Mc(i,j)),'HorizontalAlignment','center',...
             'FontSize',10,'FontWeight','bold','Color','w');
    end
end
xlabel(sprintf('rank = %d,  det = %.3f',rk_Mc,det(Mc)),'FontSize',9);

% --- Subplot 2: Closed-loop step tracking ---
subplot(1,3,2);
plot(t_sim, r_in,  'k--', 'LineWidth',1.5); hold on;
plot(t_sim, y_cl,  'b-',  'LineWidth',2);
xlabel('Time (s)','FontSize',10);
ylabel('Level (m)','FontSize',10);
title('Closed-Loop Step Tracking','FontSize',11,'FontWeight','bold');
legend({'Reference r(t)','Output y(t)=0.3h2'},'Location','southeast','FontSize',9);
grid on;

% --- Subplot 3: Both plant states under control ---
subplot(1,3,3);
plot(t_sim, x1_true,'b-','LineWidth',2); hold on;
plot(t_sim, x2_true,'r--','LineWidth',2);
xlabel('Time (s)','FontSize',10);
ylabel('Level (m)','FontSize',10);
title('Plant States Under Control','FontSize',11,'FontWeight','bold');
legend({'h1(t) Tank 1','h2(t) Tank 2'},'Location','southeast','FontSize',9);
grid on;
sgtitle('FIGURE 2 — CONTROLLABILITY ANALYSIS','FontSize',13,'FontWeight','bold');

%% =========================================================================
%  FIGURE 3 — OBSERVABILITY ANALYSIS
%  Shows: observability matrix, true vs estimated h1, estimation error
% =========================================================================
fig3 = figure('Name','Fig 3 - Observability Analysis','NumberTitle','off',...
              'Position',[960,450,900,500]);

% --- Subplot 1: Observability matrix ---
subplot(1,3,1);
imagesc(abs(Mo));
colormap(gca,'Greens');
colorbar;
xticks(1:2); yticks(1:2);
xticklabels({'x1 col','x2 col'});
yticklabels({'Row 1 (C)','Row 2 (CA)'});
title('Observability Matrix |Mo|','FontSize',11,'FontWeight','bold');
for i=1:2
    for j=1:2
        text(j,i,sprintf('%.3f',Mo(i,j)),'HorizontalAlignment','center',...
             'FontSize',10,'FontWeight','bold','Color','k');
    end
end
xlabel(sprintf('rank = %d,  det = %.3f',rk_Mo,det(Mo)),'FontSize',9);

% --- Subplot 2: True h1 vs estimated h1_hat ---
subplot(1,3,2);
plot(t_sim, x1_true,'b-', 'LineWidth',2); hold on;
plot(t_sim, x1_hat, 'r--','LineWidth',2);
xlabel('Time (s)','FontSize',10);
ylabel('Level (m)','FontSize',10);
title('True h1 vs Estimated h1-hat','FontSize',11,'FontWeight','bold');
legend({'True h1 (Tank 1)','Estimated h1-hat (Observer)'},'Location','northeast','FontSize',9);
grid on;
text(1, max(x1_hat)*0.8,'Observer converges to true state','FontSize',8,...
     'Color',[0.6 0 0]);

% --- Subplot 3: Observer estimation error ---
subplot(1,3,3);
plot(t_sim, e_obs,'m-','LineWidth',2); hold on;
yline(0,'k:','LineWidth',1.5);
xlabel('Time (s)','FontSize',10);
ylabel('Error (m)','FontSize',10);
title('Observer Error: h1 minus h1-hat','FontSize',11,'FontWeight','bold');
grid on;
text(0.5, max(abs(e_obs))*0.6, sprintf('Initial error = %.3f m',e_obs(1)),'FontSize',8);
text(8, 0.05, sprintf('Final error  = %.6f m',e_obs(end)),'FontSize',8);
sgtitle('FIGURE 3 — OBSERVABILITY ANALYSIS','FontSize',13,'FontWeight','bold');

%% =========================================================================
%  FIGURE 4 — BODE PLOT (FREQUENCY RESPONSE)
% =========================================================================
fig4 = figure('Name','Fig 4 - Bode Plot (Frequency Response)','NumberTitle','off',...
              'Position',[960,0,700,500]);

bode(sys);
grid on;
title('FIGURE 4 — Bode Plot: Frequency Response G(jw)  [G(s) = 0.15/(s^2+1.3s+0.15)]',...
      'FontSize',11,'FontWeight','bold');

%% =========================================================================
%  SUMMARY
% =========================================================================
fprintf('=================================================================\n');
fprintf('                    ANALYSIS SUMMARY\n');
fprintf('=================================================================\n');
fprintf('  A = [%.4f  %.4f; %.4f  %.4f]\n',A(1,1),A(1,2),A(2,1),A(2,2));
fprintf('  B = [%.4f; %.4f]   C = [%.4f  %.4f]   D=[%d]\n',B(1),B(2),C_s(1),C_s(2),D_s);
fprintf('  G(s) = 0.15 / (s^2 + 1.3s + 0.15)    DC gain = %.4f\n', dcgain(sys));
fprintf('  Eigenvalues: %.4f and %.4f\n', ev(1), ev(2));
fprintf('  STABILITY:            ASYMPTOTICALLY STABLE\n');
fprintf('  STATE CONTROLLABILITY:FULLY CONTROLLABLE  (rank=%d)\n', rk_Mc);
fprintf('  OUTPUT CONTROLLABILITY:FULLY CONTROLLABLE (rank=%d)\n', rk_Co);
fprintf('  OBSERVABILITY:        FULLY OBSERVABLE    (rank=%d)\n', rk_Mo);
fprintf('  Controller K = [%.4f, %.4f]  (poles at -2, -3)\n', K(1), K(2));
fprintf('  Observer  L = [%.4f; %.4f]   (poles at -4, -5)\n', L_obs(1), L_obs(2));
fprintf('=================================================================\n');
fprintf('  4 figures generated: Stability, Controllability, Observability, Bode\n');
fprintf('=================================================================\n');
