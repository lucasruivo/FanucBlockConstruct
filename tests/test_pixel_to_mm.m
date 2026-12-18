%% test_pixel_to_mm.m
% Quick sanity test: detects the first domino centroid and converts pixels -> robot (X, Y) mm.

clear; clc; close all;

repoDir = fileparts(fileparts(mfilename('fullpath')));
if isempty(repoDir), repoDir = pwd; end
load(fullfile(repoDir, 'calibration', 'table_homography.mat'));

% 1. Capture image and remove lens distortion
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

% 2. Segment white domino top face
gray = rgb2gray(imgUndistorted);
bwSolid = imfill(gray > 150, 'holes');
props = regionprops(bwSolid, 'Centroid', 'Orientation', 'Area', 'MajorAxisLength', 'MinorAxisLength');

% Filter blobs with domino aspect ratio (~2:1)
valid = false(size(props));
for k = 1:numel(props)
    ratio = props(k).MajorAxisLength / max(props(k).MinorAxisLength, 1);
    if props(k).Area > 200 && props(k).Area < 3000 && ratio > 1.4 && ratio < 2.6
        valid(k) = true;
    end
end
props = props(valid);

if isempty(props)
    error('No domino detected in image!');
end

% 3. Convert first domino centroid (u, v) to robot world (X, Y) mm
u = props(1).Centroid(1);
v = props(1).Centroid(2);
imgAngle = props(1).Orientation;
[X_target, Y_target] = transformPointsForward(tform, u, v);

figure('Name', 'Pixel-to-mm Test');
imshow(imgUndistorted); hold on;
plot(u, v, 'g+', 'MarkerSize', 15, 'LineWidth', 2);
title(sprintf('Target -> X: %.1f mm | Y: %.1f mm | Img Angle: %.1f deg', X_target, Y_target, imgAngle));

fprintf('Domino #1 -> Robot: X = %.2f mm, Y = %.2f mm, Img Angle = %.1f deg\n', X_target, Y_target, imgAngle);
