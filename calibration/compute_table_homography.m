%% compute_table_homography.m
% Step 3: Computes the projective homography (pixels -> robot world mm) from P1..P4
% and saves table_homography.mat with calibrated gripper Z heights and W/P/R orientation.

clear; clc;

calibDir = fileparts(mfilename('fullpath'));
if isempty(calibDir), calibDir = pwd; end
load(fullfile(calibDir, 'camera_calib.mat'), 'cameraParams');
load(fullfile(calibDir, 'temp_checkerboard_corners.mat'), 'ptsImage');

% 1. Replace with [X, Y] (mm) read from the Fanuc Teach Pendant at corners P1..P4
ptsRobot = [
    703.817,  -43.472;   % P1
    703.819, -185.001;   % P2
    849.735,  -40.780;   % P3
    852.039, -183.612    % P4
];

% 2. Replace with Z height and vertical gripper orientation read from the Teach Pendant
Z_domino_top = 109.444; % Z when touching the top of a domino on the table (mm)
W_vertical   = 179.222; % Vertical gripper W (deg)
P_vertical   =  -0.396; % Vertical gripper P (deg)
R_base       = -88.973; % Neutral gripper base R (deg)

Z_safe = Z_domino_top + 60; % Safe travel height (mm)
Z_pick = Z_domino_top - 15; % Gripper closing height on domino (mm)

% 3. Compute projective transformation (Pixels -> Robot World mm)
tform = fitgeotform2d(ptsImage, ptsRobot, 'projective');

% 4. Validate reprojection accuracy across the 4 corners
ptsCheck = transformPointsForward(tform, ptsImage);
errorsMM = sqrt(sum((ptsCheck - ptsRobot).^2, 2));
fprintf('Mean plane-to-plane calibration error: %.2f mm\n', mean(errorsMM));

save(fullfile(calibDir, 'table_homography.mat'), 'tform', 'cameraParams', ...
     'Z_domino_top', 'Z_safe', 'Z_pick', ...
     'W_vertical', 'P_vertical', 'R_base');
disp('File "calibration/table_homography.mat" saved successfully!');
