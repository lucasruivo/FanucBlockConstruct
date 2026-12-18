%% capture_calibration_photos.m
% Step 1: Captures checkerboard photos for intrinsic camera calibration (Camera Calibrator app).

clear; clc; close all;

calibDir = fileparts(mfilename('fullpath'));
if isempty(calibDir), calibDir = pwd; end
outDir = fullfile(calibDir, 'calibration_photos');
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

if ispc
    vid = videoinput('winvideo', 1, 'YUY2_640x480');
    set(vid, 'ReturnedColorspace', 'rgb');
    src = getselectedsource(vid);
    if isprop(src, 'ExposureMode'), src.ExposureMode = 'manual'; end
    if isprop(src, 'Exposure'), src.Exposure = -6; end
    if isprop(src, 'Brightness'), src.Brightness = 100; end
    preview(vid);
else
    cams = webcamlist;
    idxUSB = find(~contains(cams, 'FaceTime', 'IgnoreCase', true), 1);
    cam = webcam(cams{idxUSB});
    disp(cam);
    if isprop(cam, 'ExposureMode'), cam.ExposureMode = 'manual'; end
    if isprop(cam, 'Exposure'), cam.Exposure = -6; end
    if isprop(cam, 'Brightness'), cam.Brightness = 80; end
    preview(cam);
end

disp('=== INTRINSIC CAMERA CALIBRATION CAPTURE ===');
disp('Place the checkerboard at multiple positions and tilt angles on the table.');
disp('Press [ENTER] to save a photo, or type "q" + [ENTER] to finish.');

count = 0;
while true
    resp = input(sprintf('Photo #%d -> Press ENTER to capture (or "q" to quit): ', count + 1), 's');
    if strcmpi(strtrim(resp), 'q')
        break;
    end

    if ispc
        img = getsnapshot(vid);
    else
        img = snapshot(cam);
    end

    count = count + 1;
    filePath = fullfile(outDir, sprintf('calib_%02d.png', count));
    imwrite(img, filePath);
    fprintf('Saved: %s\n', filePath);
end

if ispc
    closepreview(vid);
    delete(vid);
else
    closePreview(cam);
    clear cam;
end
fprintf('Capture complete! Total photos saved: %d\n', count);
