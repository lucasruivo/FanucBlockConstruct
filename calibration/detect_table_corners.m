%% detect_table_corners.m
% Step 2: Captures an undistorted image of the flat checkerboard on the table,
% detects the 4 outer interior corners (P1..P4), and saves them for homography computation.

clear; clc; close all;

calibDir = fileparts(mfilename('fullpath'));
if isempty(calibDir), calibDir = pwd; end
load(fullfile(calibDir, 'camera_calib.mat'), 'cameraParams');

% 1. Capture frame and remove lens distortion
if ispc
    vid = videoinput('winvideo', 1, 'YUY2_640x480');
    set(vid, 'ReturnedColorspace', 'rgb');
    img = getsnapshot(vid);
    delete(vid);
else
    cams = webcamlist;
    idxUSB = find(~contains(cams, 'FaceTime', 'IgnoreCase', true), 1);
    cam = webcam(cams{idxUSB});
    pause(0.5);
    img = snapshot(cam);
    clear cam;
end
imgUndistorted = undistortImage(img, cameraParams);

% 2. Automatically detect all inner checkerboard corners
[imagePoints, boardSize] = detectCheckerboardPoints(imgUndistorted);
if isempty(imagePoints)
    error('Checkerboard not detected! Check lighting and ensure all squares are visible.');
end

numPts = size(imagePoints, 1);
nRows = boardSize(1) - 1;
cornerIdx = [1, nRows, numPts - nRows + 1, numPts];
ptsImage = imagePoints(cornerIdx, :);

% 3. Display the 4 extreme corners numbered P1 to P4
figure('Name', 'Table Calibration Points');
imshow(imgUndistorted); hold on;
plot(imagePoints(:, 1), imagePoints(:, 2), 'g.', 'MarkerSize', 10);
for k = 1:4
    plot(ptsImage(k, 1), ptsImage(k, 2), 'ro', 'MarkerSize', 14, 'LineWidth', 2);
    text(ptsImage(k, 1) + 10, ptsImage(k, 2), sprintf('P%d', k), ...
         'Color', 'yellow', 'FontSize', 14, 'FontWeight', 'bold', 'BackgroundColor', 'black');
end
title('DO NOT MOVE THE BOARD! Touch P1, P2, P3, and P4 with the closed gripper.');

save(fullfile(calibDir, 'temp_checkerboard_corners.mat'), 'ptsImage');
fprintf('Saved temporary corner pixels to calibration/temp_checkerboard_corners.mat.\n');
