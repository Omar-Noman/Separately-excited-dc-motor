%% BUILD SIMULINK MODELS: SEPARATELY EXCITED DC MOTOR
% Based on the uploaded report:
% "Modelling and Control of a Separately Excited DC Motor in MATLAB/Simulink"
%
% This script creates two Simulink models in the current MATLAB folder:
%   1) DC_Motor_Open_Loop_Report.slx
%   2) DC_Motor_PI_Control_Report.slx
%
% Model assumptions follow the report:
% - Separately excited DC motor
% - Constant field voltage Vf = 12 V
% - Constant-torque load TL = 1.5 N.m
% - Open-loop armature voltage Va = 24 V
% - PI speed reference = 600 rad/s
% - PI gains Kp = 0.035 and Ki = 0.015
%
% Run this script in MATLAB Online with Simulink available.

clear;
clc;

%% 1. PARAMETERS FROM THE REPORT (TABLE 2)

motor.ra  = 0.013;       % Armature resistance [Ohm]
motor.LAA = 0.010;       % Armature inductance [H]
motor.Va  = 24;          % Open-loop armature voltage [V]
motor.Vf  = 12;          % Field voltage [V]
motor.TL  = 1.5;         % Constant load torque [N.m]
motor.J   = 0.21;        % Moment of inertia [kg.m^2]
motor.Bm  = 1.074e-6;    % Viscous friction coefficient [N.m.s/rad]
motor.rf  = 1.43;        % Field resistance [Ohm]
motor.LFF = 0.167;       % Field inductance [H]
motor.LAF = 0.004;       % Mutual inductance [H]

controller.Kp = 0.035;
controller.Ki = 0.015;
controller.omegaRef = 600;  % Reference speed [rad/s]
controller.VaMin = 0;
controller.VaMax = 24;

simulationTime = '20';

%% 2. BUILD OPEN-LOOP MODEL

openModel = 'DC_Motor_Open_Loop_Report';
prepareModel(openModel, simulationTime);

% Field circuit
addConstant(openModel, 'Field_Voltage_Vf', motor.Vf, [35 205 105 235]);
addTransfer(openModel, 'Field_Circuit', 1, ...
    [motor.LFF motor.rf], [155 190 285 250]);
addScope(openModel, 'Field_Current_Scope', [330 195 365 225]);
addToWorkspace(openModel, 'Field_Current_To_Workspace', ...
    'if_open_loop', [330 245 440 275]);

% Armature circuit
addConstant(openModel, 'Armature_Voltage_Va', motor.Va, ...
    [35 405 105 435]);
addSum(openModel, 'Armature_Voltage_Sum', '+-', ...
    [205 385 230 445]);
addTransfer(openModel, 'Armature_Circuit', 1, ...
    [motor.LAA motor.ra], [300 385 430 445]);
addScope(openModel, 'Armature_Current_Scope', [475 385 510 415]);
addToWorkspace(openModel, 'Armature_Current_To_Workspace', ...
    'ia_open_loop', [475 430 585 460]);

% Back EMF: eb = LAF * if * omega
addProduct(openModel, 'Back_EMF_Product', [400 95 435 135]);
addGain(openModel, 'Back_EMF_Gain_LAF', motor.LAF, ...
    [485 95 555 135]);
addScope(openModel, 'Back_EMF_Scope', [585 95 620 125]);
addToWorkspace(openModel, 'Back_EMF_To_Workspace', ...
    'eb_open_loop', [585 135 695 165]);

% Electromagnetic torque: Te = LAF * if * ia
addProduct(openModel, 'Torque_Product', [615 260 650 300]);
addGain(openModel, 'Torque_Gain_LAF', motor.LAF, ...
    [700 260 770 300]);
addScope(openModel, 'Electromagnetic_Torque_Scope', ...
    [800 250 835 280]);
addToWorkspace(openModel, 'Torque_To_Workspace', ...
    'Te_open_loop', [800 290 910 320]);

% Mechanical system: omega(s)/(Te(s)-TL(s)) = 1/(J*s + Bm)
addConstant(openModel, 'Load_Torque_TL', motor.TL, ...
    [800 390 870 420]);
addSum(openModel, 'Mechanical_Torque_Sum', '+-', ...
    [930 255 955 315]);
addTransfer(openModel, 'Mechanical_Dynamics', 1, ...
    [motor.J motor.Bm], [1020 250 1150 320]);
addScope(openModel, 'Speed_Scope', [1190 245 1225 275]);
addToWorkspace(openModel, 'Speed_To_Workspace', ...
    'omega_open_loop', [1190 285 1300 315]);

% Angular displacement: theta = integral(omega)
addIntegrator(openModel, 'Angular_Displacement_Integrator', ...
    [1330 385 1365 425]);
addScope(openModel, 'Angular_Displacement_Scope', ...
    [1410 380 1445 410]);
addToWorkspace(openModel, 'Angle_To_Workspace', ...
    'theta_open_loop', [1410 420 1520 450]);

% Open-loop connections
connect(openModel, 'Field_Voltage_Vf/1', 'Field_Circuit/1');
connect(openModel, 'Field_Circuit/1', 'Field_Current_Scope/1');
connect(openModel, 'Field_Circuit/1', 'Field_Current_To_Workspace/1');
connect(openModel, 'Field_Circuit/1', 'Back_EMF_Product/1');
connect(openModel, 'Field_Circuit/1', 'Torque_Product/1');

connect(openModel, 'Armature_Voltage_Va/1', 'Armature_Voltage_Sum/1');
connect(openModel, 'Back_EMF_Gain_LAF/1', 'Armature_Voltage_Sum/2');
connect(openModel, 'Armature_Voltage_Sum/1', 'Armature_Circuit/1');
connect(openModel, 'Armature_Circuit/1', 'Armature_Current_Scope/1');
connect(openModel, 'Armature_Circuit/1', 'Armature_Current_To_Workspace/1');
connect(openModel, 'Armature_Circuit/1', 'Torque_Product/2');

connect(openModel, 'Back_EMF_Product/1', 'Back_EMF_Gain_LAF/1');
connect(openModel, 'Back_EMF_Gain_LAF/1', 'Back_EMF_Scope/1');
connect(openModel, 'Back_EMF_Gain_LAF/1', 'Back_EMF_To_Workspace/1');

connect(openModel, 'Torque_Product/1', 'Torque_Gain_LAF/1');
connect(openModel, 'Torque_Gain_LAF/1', 'Electromagnetic_Torque_Scope/1');
connect(openModel, 'Torque_Gain_LAF/1', 'Torque_To_Workspace/1');
connect(openModel, 'Torque_Gain_LAF/1', 'Mechanical_Torque_Sum/1');
connect(openModel, 'Load_Torque_TL/1', 'Mechanical_Torque_Sum/2');

connect(openModel, 'Mechanical_Torque_Sum/1', 'Mechanical_Dynamics/1');
connect(openModel, 'Mechanical_Dynamics/1', 'Speed_Scope/1');
connect(openModel, 'Mechanical_Dynamics/1', 'Speed_To_Workspace/1');
connect(openModel, 'Mechanical_Dynamics/1', 'Back_EMF_Product/2');
connect(openModel, 'Mechanical_Dynamics/1', ...
    'Angular_Displacement_Integrator/1');
connect(openModel, 'Angular_Displacement_Integrator/1', ...
    'Angular_Displacement_Scope/1');
connect(openModel, 'Angular_Displacement_Integrator/1', ...
    'Angle_To_Workspace/1');

save_system(openModel);

%% 3. BUILD CLOSED-LOOP MODEL WITH PI SPEED CONTROL

piModel = 'DC_Motor_PI_Control_Report';
prepareModel(piModel, simulationTime);

% PI controller: Va = sat(Kp*error + Ki*integral(error), 0, 24)
addConstant(piModel, 'Reference_Speed', controller.omegaRef, ...
    [35 65 105 95]);
addSum(piModel, 'Speed_Error_Sum', '+-', [155 60 180 110]);
addGain(piModel, 'Proportional_Gain_Kp', controller.Kp, ...
    [245 35 315 75]);
addIntegrator(piModel, 'Error_Integrator', [245 115 280 155]);
addGain(piModel, 'Integral_Gain_Ki', controller.Ki, ...
    [340 115 410 155]);
addSum(piModel, 'PI_Output_Sum', '++', [450 65 475 115]);
addSaturation(piModel, 'Armature_Voltage_Saturation', ...
    controller.VaMin, controller.VaMax, [525 65 600 115]);
addScope(piModel, 'Controller_Output_Scope', [635 65 670 95]);
addToWorkspace(piModel, 'Controller_Output_To_Workspace', ...
    'Va_closed_loop', [635 105 745 135]);

% Field circuit
addConstant(piModel, 'Field_Voltage_Vf', motor.Vf, ...
    [35 260 105 290]);
addTransfer(piModel, 'Field_Circuit', 1, ...
    [motor.LFF motor.rf], [155 245 285 305]);
addScope(piModel, 'Field_Current_Scope', [330 250 365 280]);
addToWorkspace(piModel, 'Field_Current_To_Workspace', ...
    'if_closed_loop', [330 290 440 320]);

% Armature circuit
addSum(piModel, 'Armature_Voltage_Sum', '+-', ...
    [735 385 760 445]);
addTransfer(piModel, 'Armature_Circuit', 1, ...
    [motor.LAA motor.ra], [830 385 960 445]);
addScope(piModel, 'Armature_Current_Scope', [1000 385 1035 415]);
addToWorkspace(piModel, 'Armature_Current_To_Workspace', ...
    'ia_closed_loop', [1000 425 1110 455]);

% Back EMF
addProduct(piModel, 'Back_EMF_Product', [470 230 505 270]);
addGain(piModel, 'Back_EMF_Gain_LAF', motor.LAF, ...
    [550 230 620 270]);
addScope(piModel, 'Back_EMF_Scope', [650 225 685 255]);
addToWorkspace(piModel, 'Back_EMF_To_Workspace', ...
    'eb_closed_loop', [650 265 760 295]);

% Electromagnetic torque
addProduct(piModel, 'Torque_Product', [1110 245 1145 285]);
addGain(piModel, 'Torque_Gain_LAF', motor.LAF, ...
    [1190 245 1260 285]);
addScope(piModel, 'Electromagnetic_Torque_Scope', ...
    [1290 240 1325 270]);
addToWorkspace(piModel, 'Torque_To_Workspace', ...
    'Te_closed_loop', [1290 280 1400 310]);

% Mechanical system
addConstant(piModel, 'Load_Torque_TL', motor.TL, ...
    [1290 385 1360 415]);
addSum(piModel, 'Mechanical_Torque_Sum', '+-', ...
    [1430 255 1455 315]);
addTransfer(piModel, 'Mechanical_Dynamics', 1, ...
    [motor.J motor.Bm], [1520 250 1650 320]);
addScope(piModel, 'Speed_Scope', [1690 245 1725 275]);
addToWorkspace(piModel, 'Speed_To_Workspace', ...
    'omega_closed_loop', [1690 285 1800 315]);

% Angular displacement
addIntegrator(piModel, 'Angular_Displacement_Integrator', ...
    [1840 385 1875 425]);
addScope(piModel, 'Angular_Displacement_Scope', ...
    [1915 380 1950 410]);
addToWorkspace(piModel, 'Angle_To_Workspace', ...
    'theta_closed_loop', [1915 420 2025 450]);

% Closed-loop controller connections
connect(piModel, 'Reference_Speed/1', 'Speed_Error_Sum/1');
connect(piModel, 'Speed_Error_Sum/1', 'Proportional_Gain_Kp/1');
connect(piModel, 'Speed_Error_Sum/1', 'Error_Integrator/1');
connect(piModel, 'Error_Integrator/1', 'Integral_Gain_Ki/1');
connect(piModel, 'Proportional_Gain_Kp/1', 'PI_Output_Sum/1');
connect(piModel, 'Integral_Gain_Ki/1', 'PI_Output_Sum/2');
connect(piModel, 'PI_Output_Sum/1', 'Armature_Voltage_Saturation/1');
connect(piModel, 'Armature_Voltage_Saturation/1', ...
    'Controller_Output_Scope/1');
connect(piModel, 'Armature_Voltage_Saturation/1', ...
    'Controller_Output_To_Workspace/1');
connect(piModel, 'Armature_Voltage_Saturation/1', ...
    'Armature_Voltage_Sum/1');

% Closed-loop motor connections
connect(piModel, 'Field_Voltage_Vf/1', 'Field_Circuit/1');
connect(piModel, 'Field_Circuit/1', 'Field_Current_Scope/1');
connect(piModel, 'Field_Circuit/1', 'Field_Current_To_Workspace/1');
connect(piModel, 'Field_Circuit/1', 'Back_EMF_Product/1');
connect(piModel, 'Field_Circuit/1', 'Torque_Product/1');

connect(piModel, 'Back_EMF_Product/1', 'Back_EMF_Gain_LAF/1');
connect(piModel, 'Back_EMF_Gain_LAF/1', 'Back_EMF_Scope/1');
connect(piModel, 'Back_EMF_Gain_LAF/1', 'Back_EMF_To_Workspace/1');
connect(piModel, 'Back_EMF_Gain_LAF/1', 'Armature_Voltage_Sum/2');

connect(piModel, 'Armature_Voltage_Sum/1', 'Armature_Circuit/1');
connect(piModel, 'Armature_Circuit/1', 'Armature_Current_Scope/1');
connect(piModel, 'Armature_Circuit/1', 'Armature_Current_To_Workspace/1');
connect(piModel, 'Armature_Circuit/1', 'Torque_Product/2');

connect(piModel, 'Torque_Product/1', 'Torque_Gain_LAF/1');
connect(piModel, 'Torque_Gain_LAF/1', 'Electromagnetic_Torque_Scope/1');
connect(piModel, 'Torque_Gain_LAF/1', 'Torque_To_Workspace/1');
connect(piModel, 'Torque_Gain_LAF/1', 'Mechanical_Torque_Sum/1');
connect(piModel, 'Load_Torque_TL/1', 'Mechanical_Torque_Sum/2');

connect(piModel, 'Mechanical_Torque_Sum/1', 'Mechanical_Dynamics/1');
connect(piModel, 'Mechanical_Dynamics/1', 'Speed_Scope/1');
connect(piModel, 'Mechanical_Dynamics/1', 'Speed_To_Workspace/1');
connect(piModel, 'Mechanical_Dynamics/1', 'Back_EMF_Product/2');
connect(piModel, 'Mechanical_Dynamics/1', 'Speed_Error_Sum/2');
connect(piModel, 'Mechanical_Dynamics/1', ...
    'Angular_Displacement_Integrator/1');
connect(piModel, 'Angular_Displacement_Integrator/1', ...
    'Angular_Displacement_Scope/1');
connect(piModel, 'Angular_Displacement_Integrator/1', ...
    'Angle_To_Workspace/1');

save_system(piModel);

%% 4. OPEN BOTH CREATED MODELS

open_system(openModel);
open_system(piModel);

fprintf('\nTwo Simulink models have been created in:\n%s\n', pwd);
fprintf('1. %s.slx\n', openModel);
fprintf('2. %s.slx\n', piModel);
fprintf('\nOpen each model and press Run to simulate it.\n');
fprintf('The To Workspace blocks export signals for later plotting.\n');

%% LOCAL HELPER FUNCTIONS

function prepareModel(modelName, stopTime)
    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end

    modelFile = [modelName '.slx'];
    if exist(modelFile, 'file') == 2
        delete(modelFile);
    end

    new_system(modelName);
    set_param(modelName, ...
        'Solver', 'ode45', ...
        'StopTime', stopTime, ...
        'RelTol', '1e-7', ...
        'AbsTol', '1e-9');
end

function addConstant(modelName, blockName, value, position)
    add_block('simulink/Sources/Constant', ...
        [modelName '/' blockName], ...
        'Value', num2str(value, 16), ...
        'Position', position);
end

function addTransfer(modelName, blockName, numerator, denominator, position)
    add_block('simulink/Continuous/Transfer Fcn', ...
        [modelName '/' blockName], ...
        'Numerator', mat2str(numerator), ...
        'Denominator', mat2str(denominator), ...
        'Position', position);
end

function addGain(modelName, blockName, gainValue, position)
    add_block('simulink/Math Operations/Gain', ...
        [modelName '/' blockName], ...
        'Gain', num2str(gainValue, 16), ...
        'Position', position);
end

function addSum(modelName, blockName, signs, position)
    add_block('simulink/Math Operations/Sum', ...
        [modelName '/' blockName], ...
        'Inputs', signs, ...
        'Position', position);
end

function addProduct(modelName, blockName, position)
    add_block('simulink/Math Operations/Product', ...
        [modelName '/' blockName], ...
        'Inputs', '**', ...
        'Position', position);
end

function addIntegrator(modelName, blockName, position)
    add_block('simulink/Continuous/Integrator', ...
        [modelName '/' blockName], ...
        'InitialCondition', '0', ...
        'Position', position);
end

function addSaturation(modelName, blockName, lowerLimit, upperLimit, position)
    add_block('simulink/Discontinuities/Saturation', ...
        [modelName '/' blockName], ...
        'LowerLimit', num2str(lowerLimit, 16), ...
        'UpperLimit', num2str(upperLimit, 16), ...
        'Position', position);
end

function addScope(modelName, blockName, position)
    add_block('simulink/Sinks/Scope', ...
        [modelName '/' blockName], ...
        'Position', position);
end

function addToWorkspace(modelName, blockName, variableName, position)
    add_block('simulink/Sinks/To Workspace', ...
        [modelName '/' blockName], ...
        'VariableName', variableName, ...
        'SaveFormat', 'Timeseries', ...
        'Position', position);
end

function connect(modelName, source, destination)
    add_line(modelName, source, destination, 'autorouting', 'on');
end
