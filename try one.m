
%% SEPARATELY EXCITED DC MOTOR
% Based on the uploaded engineering report
% Open-loop and PI-controlled closed-loop simulation

clear;
clc;
close all;

%% 1. MOTOR PARAMETERS FROM REPORT - TABLE 2

motor.ra  = 0.013;       % Armature resistance [Ohm]
motor.LAA = 0.010;       % Armature inductance [H]
motor.Va  = 24;          % Armature voltage [V]
motor.Vf  = 12;          % Field voltage [V]
motor.TL  = 1.5;         % Load torque [N.m]
motor.J   = 0.21;        % Moment of inertia [kg.m^2]
motor.Bm  = 1.074e-6;    % Friction coefficient [N.m.s/rad]
motor.rf  = 1.43;        % Field resistance [Ohm]
motor.LFF = 0.167;       % Field inductance [H]
motor.LAF = 0.004;       % Mutual inductance [H]

%% 2. SIMULATION SETTINGS

tSpan = [0 20];

% Open-loop initial conditions:
% [Field current; Armature current; Speed; Angular displacement]

x0 = [0; 0; 0; 0];

options = odeset('RelTol',1e-7,'AbsTol',1e-9);

%% 3. OPEN-LOOP SIMULATION

[tOL,xOL] = ode45( ...
    @(t,x) openLoopODE(t,x,motor), ...
    tSpan,x0,options);

% Extract variables

ifOL = xOL(:,1);
iaOL = xOL(:,2);
wOL  = xOL(:,3);
thetaOL = xOL(:,4);

% Calculate back EMF and electromagnetic torque

ebOL = motor.LAF .* ifOL .* wOL;

TeOL = motor.LAF .* ifOL .* iaOL;

rpmOL = wOL .* 60/(2*pi);

%% 4. THEORETICAL STEADY-STATE VALIDATION

if_ss = motor.Vf/motor.rf;

% Effective motor constant

K = motor.LAF * if_ss;

% Calculate theoretical steady-state speed

w_ss = (K*motor.Va/motor.ra - motor.TL) / ...
       (K^2/motor.ra + motor.Bm);

% Calculate steady-state current and torque

ia_ss = (motor.TL + motor.Bm*w_ss)/K;

Te_ss = K*ia_ss;

rpm_ss = w_ss*60/(2*pi);

fprintf('\n===== OPEN-LOOP RESULTS =====\n');

fprintf('Field current: %.4f A\n',if_ss);

fprintf('Effective motor constant: %.6f\n',K);

fprintf('Armature current: %.4f A\n',ia_ss);

fprintf('Steady-state speed: %.3f rad/s\n',w_ss);

fprintf('Steady-state speed: %.1f RPM\n',rpm_ss);

fprintf('Electromagnetic torque: %.4f N.m\n',Te_ss);

fprintf('\nSimulation at 20 seconds:\n');

fprintf('Field current: %.4f A\n',ifOL(end));

fprintf('Armature current: %.4f A\n',iaOL(end));

fprintf('Motor speed: %.3f rad/s\n',wOL(end));

fprintf('Electromagnetic torque: %.4f N.m\n',TeOL(end));

%% 5. OPEN-LOOP SIMULATION GRAPHS

figure('Name','Open-Loop DC Motor','Color','w');

subplot(3,2,1);

plot(tOL,wOL,'LineWidth',1.5);

grid on;

xlabel('Time [s]');
ylabel('Speed [rad/s]');

title('Open-Loop Speed Response');

subplot(3,2,2);

plot(tOL,ifOL,'LineWidth',1.5);

grid on;

xlabel('Time [s]');
ylabel('Field current [A]');

title('Field Current Response');

subplot(3,2,3);

plot(tOL,iaOL,'LineWidth',1.5);

grid on;

xlabel('Time [s]');
ylabel('Armature current [A]');

title('Armature Current Response');

subplot(3,2,4);

plot(tOL,TeOL,'LineWidth',1.5);

hold on;

plot(tOL,motor.TL*ones(size(tOL)),'--');

grid on;

xlabel('Time [s]');
ylabel('Torque [N.m]');

title('Electromagnetic Torque');

legend('Motor torque','Load torque');

subplot(3,2,5);

plot(tOL,thetaOL,'LineWidth',1.5);

grid on;

xlabel('Time [s]');
ylabel('Angular displacement [rad]');

title('Angular Displacement');

subplot(3,2,6);

plot(tOL,ebOL,'LineWidth',1.5);

grid on;

xlabel('Time [s]');
ylabel('Back EMF [V]');

title('Back EMF Response');

%% 6. TORQUE-SPEED CHARACTERISTIC

omegaChar = linspace(0,motor.Va/K,300);

torqueChar = (K/motor.ra) .* ...
             (motor.Va-K.*omegaChar);

figure('Name','Torque-Speed Characteristic','Color','w');

plot(omegaChar,torqueChar,'LineWidth',1.7);

grid on;

xlabel('Angular speed [rad/s]');

ylabel('Electromagnetic torque [N.m]');

title('DC Motor Torque-Speed Characteristic');

%% 7. PI CONTROLLER PARAMETERS FROM REPORT

controller.Kp = 0.035;

controller.Ki = 0.015;

controller.omegaRef = 600;

controller.VaMin = 0;

controller.VaMax = 24;

% Closed-loop initial conditions:
% [Field current; Armature current; Speed;
%  Angular displacement; Integral of speed error]

x0CL = [0; 0; 0; 0; 0];

%% 8. CLOSED-LOOP SIMULATION

[tCL,xCL] = ode45( ...
    @(t,x) closedLoopODE(t,x,motor,controller), ...
    tSpan,x0CL,options);

% Extract variables

ifCL = xCL(:,1);
iaCL = xCL(:,2);
wCL = xCL(:,3);
thetaCL = xCL(:,4);
intError = xCL(:,5);

% Calculate speed error

error = controller.omegaRef-wCL;

% Calculate controller output

VaRaw = controller.Kp.*error + ...
        controller.Ki.*intError;

% Apply voltage saturation

VaCL = min(max(VaRaw,controller.VaMin), ...
           controller.VaMax);

% Calculate electromagnetic torque and back EMF

TeCL = motor.LAF .* ifCL .* iaCL;

ebCL = motor.LAF .* ifCL .* wCL;

rpmCL = wCL .* 60/(2*pi);

%% 9. THEORETICAL CLOSED-LOOP VALUES

iaReference = (motor.TL + ...
    motor.Bm*controller.omegaRef)/K;

VaReference = motor.ra*iaReference + ...
              K*controller.omegaRef;

fprintf('\n===== CLOSED-LOOP RESULTS =====\n');

fprintf('Reference speed: %.2f rad/s\n', ...
    controller.omegaRef);

fprintf('Kp: %.4f\n',controller.Kp);

fprintf('Ki: %.4f\n',controller.Ki);

fprintf('Theoretical armature voltage: %.4f V\n', ...
    VaReference);

fprintf('Theoretical armature current: %.4f A\n', ...
    iaReference);

fprintf('\nSimulation at 20 seconds:\n');

fprintf('Field current: %.4f A\n',ifCL(end));

fprintf('Armature current: %.4f A\n',iaCL(end));

fprintf('Motor speed: %.3f rad/s\n',wCL(end));

fprintf('Motor speed: %.1f RPM\n',rpmCL(end));

fprintf('Speed error: %.4f rad/s\n',error(end));

fprintf('Armature voltage: %.4f V\n',VaCL(end));

fprintf('Electromagnetic torque: %.4f N.m\n',TeCL(end));

%% 10. CLOSED-LOOP SIMULATION GRAPHS

figure('Name','Closed-Loop DC Motor with PI Control', ...
       'Color','w');

subplot(3,2,1);

plot(tCL,wCL,'LineWidth',1.5);

hold on;

plot(tCL,controller.omegaRef*ones(size(tCL)),'--');

grid on;

xlabel('Time [s]');
ylabel('Speed [rad/s]');

title('Closed-Loop Speed Response');

legend('Motor speed','Reference speed');

subplot(3,2,2);

plot(tCL,VaCL,'LineWidth',1.5);

grid on;

xlabel('Time [s]');
ylabel('Armature voltage [V]');

title('PI Controller Output');

subplot(3,2,3);

plot(tCL,iaCL,'LineWidth',1.5);

grid on;

xlabel('Time [s]');
ylabel('Armature current [A]');

title('Closed-Loop Armature Current');

subplot(3,2,4);

plot(tCL,TeCL,'LineWidth',1.5);

hold on;

plot(tCL,motor.TL*ones(size(tCL)),'--');

grid on;

xlabel('Time [s]');
ylabel('Torque [N.m]');

title('Closed-Loop Electromagnetic Torque');

legend('Motor torque','Load torque');

subplot(3,2,5);

plot(tCL,ifCL,'LineWidth',1.5);

grid on;

xlabel('Time [s]');
ylabel('Field current [A]');

title('Closed-Loop Field Current');

subplot(3,2,6);

plot(tCL,thetaCL,'LineWidth',1.5);

grid on;

xlabel('Time [s]');
ylabel('Angular displacement [rad]');

title('Closed-Loop Angular Displacement');

%% 11. SIMULATION COMPLETED

fprintf('\n===== SIMULATION COMPLETED =====\n');

fprintf('Expected open-loop speed: approximately 697.7 rad/s\n');

fprintf('Expected field current: approximately 8.39 A\n');

fprintf('Expected closed-loop speed: approximately 599.4 rad/s\n');

fprintf('Expected controller voltage: approximately 20.7 V\n');

%% LOCAL FUNCTION 1: OPEN-LOOP MOTOR MODEL

function dx = openLoopODE(~,x,motor)

    ifield = x(1);

    ia = x(2);

    omega = x(3);

    % Field circuit

    difield = (motor.Vf-motor.rf*ifield)/motor.LFF;

    % Back EMF

    eb = omega*motor.LAF*ifield;

    % Armature circuit

    dia = (motor.Va-motor.ra*ia-eb)/motor.LAA;

    % Electromagnetic torque

    Te = motor.LAF*ifield*ia;

    % Mechanical equation

    domega = (Te-motor.Bm*omega-motor.TL)/motor.J;

    % Angular displacement

    dtheta = omega;

    dx = [difield;dia;domega;dtheta];

end

%% LOCAL FUNCTION 2: CLOSED-LOOP MOTOR MODEL

function dx = closedLoopODE(~,x,motor,controller)

    ifield = x(1);

    ia = x(2);

    omega = x(3);

    integralError = x(5);

    % Speed error

    error = controller.omegaRef-omega;

    % PI controller

    VaRaw = controller.Kp*error + ...
            controller.Ki*integralError;

    % Saturation: 0 <= Va <= 24 V

    Va = min(max(VaRaw,controller.VaMin), ...
             controller.VaMax);

    % Field circuit

    difield = (motor.Vf-motor.rf*ifield)/motor.LFF;

    % Back EMF

    eb = omega*motor.LAF*ifield;

    % Armature circuit

    dia = (Va-motor.ra*ia-eb)/motor.LAA;

    % Electromagnetic torque

    Te = motor.LAF*ifield*ia;

    % Mechanical equation

    domega = (Te-motor.Bm*omega-motor.TL)/motor.J;

    % Angular displacement

    dtheta = omega;

    % Integral of speed error

    dIntegralError = error;

    dx = [difield;dia;domega;dtheta;dIntegralError];

end
