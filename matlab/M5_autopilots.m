% MatLab tutorial 5 (M5): Autopilots - QUANSER Aero (2 DOF helicopter)
% Control and Guidance - EETAC (UPC)
% Authors: Oscar Gonzalo Aran, Adam Ruiz Herrero
%
% Requirements: MATLAB + Control System Toolbox + Simulink.
% The course Simulink models (s_aero_2dof_TClass_control.slx and
% s_aero_2dof_Tlqr_control.slx) are NOT included in this repository:
% copy them into the ../models folder before running this script.

clear; close all; clc
here = fileparts(mfilename('fullpath'));
m5   = fullfile(fileparts(here),'models');     % folder with the supplied .slx models
addpath(m5);
d2r = pi/180;

%% Question 1: parameters and transfer functions
Jp = 0.0219; Dp = 0.00711; Ksp = 0.0375; Kpp = 0.0011; Kpy = 0.0021;
Jy = 0.022;  Dy = 0.022;   Kyy = 0.0022; Kyp = -0.0027;
s = tf('s');
G11 = Kpp/(Jp*s^2+Dp*s+Ksp)      % Theta/Vp
G12 = Kpy/(Jp*s^2+Dp*s+Ksp)      % Theta/Vy
G21 = Kyp/(Jy*s^2+Dy*s)          % Psi/Vp
G22 = Kyy/(Jy*s^2+Dy*s)          % Psi/Vy

%% Question 2: poles, gains and interaction
damp(G11)
damp(G22)
dc_p = [dcgain(G11) dcgain(G12)]                       % rad/V
lambda11 = (Kpp*Kyy)/(Kpp*Kyy - Kpy*Kyp)               % relative gain (constant)

%% Questions 4-6: classical controllers designed on the direct transfer functions
numP = 84.7*[1 0.198 1.623];   denP = [1 2.417 0.222];      % pitch controller
numY = 100.9*[1 9.90 14.21];   denY = [1 9.52 28.47];       % yaw controller
Cp = tf(numP,denP)
Cy = tf(numY,denY)
Tp = feedback(Cp*G11,1); Ty = feedback(Cy*G22,1);
damp(Tp)
damp(Ty)
[Gm_p,Pm_p] = margin(Cp*G11)
[Gm_y,Pm_y] = margin(Cy*G22)
info_p = stepinfo(20*Tp)                  % 20 deg pitch step, linear model
info_y = stepinfo(90*Ty)                  % 90 deg yaw step, linear model
Up = feedback(Cp,G11); Uy = feedback(Cy,G22);     % control effort u/r
Vmax_lin = [max(abs(step(20*d2r*Up,6))) max(abs(step(90*d2r*Uy,6)))]

% Simulink: decoupled (Kpy = Kyp = 0) and complete model
res_dec = run_class(m5,here,numP,denP,numY,denY,true);
res_cpl = run_class(m5,here,numP,denP,numY,denY,false);
report('Classical, decoupled model',res_dec);
report('Classical, coupled model',res_cpl);

% Retuned pair for the coupled plant (no saturation)
numP2 = 66.04*[1 0.3747 1.0470];   denP2 = [1 1.5432 0.7259];
numY2 = 3.033*[1 3.5074 0.3024];   denY2 = [1 39.242 0.9993];
res_cpl2 = run_class(m5,here,numP2,denP2,numY2,denY2,false);
report('Classical retuned, coupled model',res_cpl2);

%% Question 9 (in lab): robust redesign of the classical pair after the first two real tests
% Pitch: PID with filtered derivative   Cp3 = Kp + Ki/s + Kd*wf*s/(s+wf)
numP3 = [1340.6 1107.49 273.34];   denP3 = [1 20.437 0];     % tested in the lab
Cp3 = tf(numP3,denP3)
wf3 = denP3(2); Ki3 = numP3(3)/wf3; Kp3 = (numP3(2)-Ki3)/wf3; Kd3 = (numP3(1)-Kp3)/wf3;
PID3 = [Kp3 Ki3 Kd3 wf3]                      % = [53.54 13.37 62.98 20.44]
% Yaw: lead (the plant already has an integrator)
numY3 = [221.77 350.58];    denY3 = [1 22.65];
Cy3 = tf(numY3,denY3)
[Gm_p3,Pm_p3] = margin(Cp3*G11)
[Gm_y3,Pm_y3] = margin(Cy3*G22)
Gfull = tf(ss([0 0 1 0;0 0 0 1;-Ksp/Jp 0 -Dp/Jp 0;0 0 0 -Dy/Jy], ...
              [0 0;0 0;Kpp/Jp Kpy/Jp;Kyp/Jy Kyy/Jy],[1 0 0 0;0 1 0 0],zeros(2)));
Tmimo3 = feedback(Gfull*append(Cp3,Cy3),eye(2));      % complete (coupled) closed loop
damp(Tmimo3)
res_dec3 = run_class(m5,here,numP3,denP3,numY3,denY3,true);
res_cpl3 = run_class(m5,here,numP3,denP3,numY3,denY3,false);
report('Classical robust, decoupled model',res_dec3);
report('Classical robust, coupled model',res_cpl3);

%% Question 7: state space model
A = [0 0 1 0; 0 0 0 1; -Ksp/Jp 0 -Dp/Jp 0; 0 0 0 -Dy/Jy]
B = [0 0; 0 0; Kpp/Jp Kpy/Jp; Kyp/Jy Kyy/Jy]
C = [1 0 0 0; 0 1 0 0]
D = zeros(2,2);
sys = ss(A,B,C,D);
Controllability = rank(ctrb(A,B))
Observability   = rank(obsv(A,C))
eig(A)
tf(sys)

%% Question 8: LQR (Bryson's rule)
th_max = 20*d2r; psi_max = 90*d2r; V_max = 24;          % first choice
Q0 = diag([1/th_max^2, 1/psi_max^2, 0, 0]); R0 = diag([1/V_max^2, 1/V_max^2]);
[K0,~,e0] = lqr(A,B,Q0,R0)
th_max = 15*d2r; psi_max = 75*d2r;                      % tuned for the step response
Q = diag([1/th_max^2, 1/psi_max^2, 0, 0])
R = diag([1/V_max^2, 1/V_max^2])
[K,S,e] = lqr(A,B,Q,R)
damp(A-B*K)
xss = -(A-B*K)\(B*K*[10*d2r; 45*d2r; 0; 0]);            % steady state, no prefilter
ess_theory_deg = ([10;45] - xss(1:2)/d2r)'
K_lqr = K;
K = K0;    res_lqr0 = run_lqr(m5,here); report('LQR first choice',res_lqr0);
K = K_lqr; res_lqr  = run_lqr(m5,here); report('LQR final',res_lqr);

save(fullfile(here,'m5_results.mat'),'res_*','K','K0','numP','denP','numY','denY', ...
     'numP2','denP2','numY2','denY2','numP3','denP3','numY3','denY3');

%% Figures
f = @(n,w) figure('Name',n,'Color','w','Position',[60 60 w 400]);
plot2(f('fig_dec',900), res_dec, 'Classical controllers, decoupled model');
plot2(f('fig_cpl',900), res_cpl, 'Classical controllers, coupled model');
plot2(f('fig_cpl2',900),res_cpl2,'Retuned classical controllers, coupled model');
plot2(f('fig_cpl3',900),res_cpl3,'Robust classical controllers (redesign in the lab), coupled model');
plot2(f('fig_lqr',900), res_lqr, 'LQR (final Q and R), coupled model');
plot2(f('fig_lqr0',900),res_lqr0,'LQR (first choice of Q and R), coupled model');

figure('Name','fig_rl','Color','w','Position',[60 60 900 330]);
subplot(1,2,1); rlocus(Cp*G11); title('Root locus C_p(s)G_{11}(s)'); hold on
plot(pole(Tp),'r.','MarkerSize',14); axis([-3 0.5 -3 3])
subplot(1,2,2); rlocus(Cy*G22); title('Root locus C_y(s)G_{22}(s)'); hold on
plot(pole(Ty),'r.','MarkerSize',14); axis([-10 1 -6 6])

figure('Name','fig_step','Color','w','Position',[60 60 900 330]);
subplot(1,2,1); step(20*Tp,8); grid on; ylabel('\theta (deg)'); title('Pitch: 20 deg step with G_{11}')
subplot(1,2,2); step(90*Ty,8); grid on; ylabel('\psi (deg)');   title('Yaw: 90 deg step with G_{22}')

figure('Name','fig_pz','Color','w','Position',[60 60 560 330]);
plot(real(eig(A)),imag(eig(A)),'kx',real(eig(A-B*K)),imag(eig(A-B*K)),'bo','MarkerSize',8,'LineWidth',1.2); grid on
xlabel('Real axis (s^{-1})'); ylabel('Imaginary axis (rad/s)');
legend('Open loop','LQR','Location','northeast'); axis([-2.5 0.5 -3 3]);
title('Eigenvalues of A and A-BK')

% Simulink diagrams with our controllers / K
mdl = 's_aero_2dof_TClass_control'; open_system(fullfile(m5,[mdl '.slx']));
set_param([mdl '/Pitch controller'],'Numerator',mat2str(numP,8),'Denominator',mat2str(denP,8));
set_param([mdl '/Yaw controller'],'Numerator',mat2str(numY,8),'Denominator',mat2str(denY,8));
print(['-s' mdl],'-dpng','-r200',fullfile(here,'sim_class.png'));
open_system([mdl '/Quanser AERO Model']);
print(['-s' mdl '/Quanser AERO Model'],'-dpng','-r200',fullfile(here,'sim_aero.png'));
close_system(mdl,0);
mdl = 's_aero_2dof_Tlqr_control'; open_system(fullfile(m5,[mdl '.slx']));
print(['-s' mdl],'-dpng','-r200',fullfile(here,'sim_lqr.png'));
open_system([mdl '/State X']); print(['-s' mdl '/State X'],'-dpng','-r200',fullfile(here,'sim_statex.png'));
close_system(mdl,0);

fs = findall(0,'Type','figure');
for k = 1:numel(fs)
    try, theme(fs(k),'light'); catch, end
    drawnow; exportgraphics(fs(k),fullfile(here,[fs(k).Name '.pdf']),'ContentType','vector');
end
disp('M5 DONE')

%% ---------------- local functions ----------------
function res = run_class(m5,here,numP,denP,numY,denY,decoupled)
    mdl = 's_aero_2dof_TClass_control';
    load_system(fullfile(m5,[mdl '.slx']));
    set_param([mdl '/Pitch controller'],'Numerator',mat2str(numP,8),'Denominator',mat2str(denP,8));
    set_param([mdl '/Yaw controller'],'Numerator',mat2str(numY,8),'Denominator',mat2str(denY,8));
    sig = {'Degrees to Radians',1,'rp'; 'Degrees to Radians1',1,'ry'; 'Switch',1,'Vp'; 'Switch1',1,'Vy'; ...
           'Quanser AERO Model',1,'th'; 'Quanser AERO Model',2,'ps'};
    res = simlog(mdl,sig,decoupled);
end

function res = run_lqr(m5,here)
    mdl = 's_aero_2dof_Tlqr_control';
    load_system(fullfile(m5,[mdl '.slx']));
    sig = {'Degrees to Radians',1,'rp'; 'Degrees to Radians1',1,'ry'; '+//- 24V',1,'V'; 'State-Space',1,'y'};
    res = simlog(mdl,sig,false);
end

function res = simlog(mdl,sig,decoupled)
    for i = 1:size(sig,1)
        nm = ['log_' sig{i,3}]; blk = [mdl '/' nm];
        if getSimulinkBlockHandle(blk) == -1
            add_block('simulink/Sinks/To Workspace',blk,'VariableName',sig{i,3},'SaveFormat','Array');
            ph = get_param([mdl '/' sig{i,1}],'PortHandles'); ph2 = get_param(blk,'PortHandles');
            add_line(mdl,ph.Outport(sig{i,2}),ph2.Inport(1),'autorouting','on');
        end
    end
    if decoupled
        assignin('base','Kpy',0); assignin('base','Kyp',0);
    end
    out = sim(mdl,'StopTime','30','SaveTime','on','TimeSaveName','tout', ...
              'ReturnWorkspaceOutputs','on','LimitDataPoints','off');
    if decoupled
        assignin('base','Kpy',0.0021); assignin('base','Kyp',-0.0027);
    end
    res.t = out.tout; r2d = 180/pi;
    res.rp = out.rp*r2d; res.ry = out.ry*r2d;
    if isprop(out,'V') || any(strcmp(out.who,'V'))
        res.Vp = out.V(:,1); res.Vy = out.V(:,2); res.th = out.y(:,1)*r2d; res.ps = out.y(:,2)*r2d;
    else
        res.Vp = out.Vp; res.Vy = out.Vy; res.th = out.th*r2d; res.ps = out.ps*r2d;
    end
    n = numel(res.th);
    if numel(res.t) ~= n, res.t = (0:n-1)'*30/(n-1); end
    close_system(mdl,0);
end

function report(name,res)
    fprintf('\n===== %s\n',name);
    ax = {'pitch',res.th,res.rp,res.Vp; 'yaw',res.ps,res.ry,res.Vy};
    for a = 1:2
        y = ax{a,2}; r = ax{a,3}; u = ax{a,4}; t = res.t;
        fprintf('%s: max|V| = %.1f V, time saturated = %.1f %%\n',ax{a,1},max(abs(u)),100*mean(abs(u)>23.99));
        k0 = [1; find(diff(r)~=0)+1]; k0(end+1) = numel(t);
        for i = 1:numel(k0)-1
            idx = k0(i):k0(i+1)-1; if numel(idx) < 10, continue, end
            if k0(i)==1, r0 = 0; else, r0 = r(k0(i)-1); end
            in = stepinfo(y(idx)-y(idx(1)),t(idx)-t(idx(1)));
            fprintf('   t=%5.1f s step %6.1f deg: PO=%6.2f %%   tp=%5.2f s   ess=%5.2f deg\n', ...
                t(k0(i)),r(k0(i))-r0,in.Overshoot,in.PeakTime,abs(r(idx(end))-y(idx(end))));
        end
    end
end

function plot2(fh,res,ttl)
    figure(fh); c1 = [0 0.447 0.741]; c2 = [0.85 0.325 0.098];
    subplot(1,2,1); hold on
    plot(res.t,res.th,'Color',c1); plot(res.t,res.ps,'Color',c2);
    plot(res.t,res.rp,'k--'); plot(res.t,res.ry,'k:'); grid on; box on; xlim([0 30])
    xlabel('Time (s)'); ylabel('Angle (deg)'); title('Pitch and yaw');
    legend({'\theta','\psi','\theta_{ref}','\psi_{ref}'},'Location','southoutside','Orientation','horizontal');
    subplot(1,2,2); hold on
    plot(res.t,res.Vp,'Color',c1); plot(res.t,res.Vy,'Color',c2); grid on; box on; xlim([0 30]); ylim([-26 26])
    xlabel('Time (s)'); ylabel('Voltage (V)'); title('Rotor voltages');
    legend({'V_p','V_y'},'Location','southoutside','Orientation','horizontal');
    sgtitle(ttl);
end
