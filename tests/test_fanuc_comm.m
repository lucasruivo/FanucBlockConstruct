%% test_fanuc_comm.m
% Standalone Fanuc RobCOMM communication test: reads pose, executes mandatory joint move,
% performs a safe +20 mm Cartesian Z lift, and tests pneumatic gripper open/close.

clear; close all; clc; clear robCOMM;

repoDir = fileparts(fileparts(mfilename('fullpath')));
if isempty(repoDir), repoDir = pwd; end
addpath(fullfile(repoDir, 'fanuctoolbox'));

% 1. Connect to RobCOMM (use '192.168.0.229' or '192.168.0.230' depending on controller IP)
robotIP = '192.168.0.230';
robCOMM = Comm_Open(4900, robotIP);
cleanupObj = onCleanup(@() Comm_Close(robCOMM));

% 2. Read current pose to verify communication
j = Get_Joints(robCOMM);
pos = Get_Cart_Abs(robCOMM);
disp('Current joints (deg):'); disp(j);
disp('Current Cartesian pose [X Y Z; W P R]:'); disp(pos);

% 3. MANDATORY IN ROBCOMM: execute a Joint move first
Mov_Joints(robCOMM, j(1), j(2), j(3), j(4), j(5), j(6), 0, 200, 1);
WaitForFanucToStop(robCOMM);

% 4. Test safe Cartesian lift (+20 mm in Z)
pos = Get_Cart_Abs(robCOMM); % pos(1,:) = [X Y Z], pos(2,:) = [W P R]
Mov_Cart_Abs(robCOMM, pos(1, 1), pos(1, 2), pos(1, 3) + 20, ...
             pos(2, 1), pos(2, 2), pos(2, 3), 0, 1, 1, 0, 0, 0, 1, 200, 1);
WaitForFanucToStop(robCOMM);

% 5. Test pneumatic gripper
Gripper_Open(robCOMM, 1);
pause(1);
Gripper_Close(robCOMM, 1);

% 6. Close connection
Comm_Close(robCOMM);
