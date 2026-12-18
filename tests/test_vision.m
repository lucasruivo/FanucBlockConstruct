%% test_vision.m
% Standalone computer vision test: detects dominoes (60x30x30 mm, values 1..5)
% on a matte black background and prints pip values, centers (mm), and world angles.

clear; clc; close all;

%% 1. Configuration & Calibration
repoDir = fileparts(fileparts(mfilename('fullpath')));
if isempty(repoDir), repoDir = pwd; end
calibData    = load(fullfile(repoDir, 'calibration', 'table_homography.mat'));
cameraParams = calibData.cameraParams;  % cameraParameters object
tform        = calibData.tform;         % projtform2d (Pixels -> Robot World mm)

% Nominal domino dimensions (mm)
dominoLengthMM = 60.0;
dominoWidthMM  = 30.0;
dominoTolMM    = 12.0;
minPipDiamMM   = 4.0;
maxPipDiamMM   = 11.0;
minPipCirc     = 0.55;
showDebug      = true;

%% 2. Acquisition & Lens Undistortion
if ispc
    vid = videoinput('winvideo', 1, 'YUY2_640x480');
    set(vid, 'ReturnedColorspace', 'rgb');
    imgRaw = getsnapshot(vid);
    delete(vid);
else
    cams = webcamlist;
    idxUSB = find(~contains(cams, 'FaceTime', 'IgnoreCase', true), 1);
    cam = webcam(cams{idxUSB});
    pause(0.5);
    imgRaw = snapshot(cam);
    clear cam;
end

img = undistortImage(imgRaw, cameraParams);

%% 3. White Rectangle Segmentation (Matte Black Background)
gray = rgb2gray(img);
bwWhite = imbinarize(gray);
bwWhite = imopen(bwWhite, strel('disk', 1));

bwSolid = imfill(bwWhite, 'holes');
bwSolid = bwareaopen(bwSolid, 400);

[L, numCandidates] = bwlabel(bwSolid);
domStats = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');

%% 4. Geometric Filtering (mm) & Pip Counting
dominoes = struct('id', {}, 'num1', {}, 'num2', {}, ...
                  'center_mm', {}, 'center1_mm', {}, 'center2_mm', {}, ...
                  'angle_mm', {}, 'center_px', {}, 'center1_px', {}, 'center2_px', {});

rectFactor = sqrt(3) / 2;
validCount = 0;

for k = 1:numCandidates
    c   = domStats(k).Centroid;
    ori = domStats(k).Orientation;
    a   = (domStats(k).MajorAxisLength / 2) * rectFactor;
    b   = (domStats(k).MinorAxisLength / 2) * rectFactor;

    longAxis  = [cosd(ori), -sind(ori)];
    shortAxis = [sind(ori),  cosd(ori)];

    pL1_mm = px2mm(c - a * longAxis, tform);
    pL2_mm = px2mm(c + a * longAxis, tform);
    lengthMM = hypot(pL2_mm(1) - pL1_mm(1), pL2_mm(2) - pL1_mm(2));

    pC1_mm = px2mm(c - b * shortAxis, tform);
    pC2_mm = px2mm(c + b * shortAxis, tform);
    widthMM = hypot(pC2_mm(1) - pC1_mm(1), pC2_mm(2) - pC1_mm(2));

    if abs(lengthMM - dominoLengthMM) > dominoTolMM || abs(widthMM - dominoWidthMM) > dominoTolMM
        if showDebug
            fprintf('Candidate %d rejected by size: %.1f x %.1f mm\n', k, lengthMM, widthMM);
        end
        continue;
    end

    domMask = (L == k);
    domPips = domMask & ~bwWhite;
    domPips = imclose(domPips, strel('disk', 1));
    domPips = imfill(domPips, 'holes');

    pipStats = regionprops(domPips, 'Centroid', 'EquivDiameter', 'Circularity');
    if isempty(pipStats)
        continue;
    end

    pipPtsPx = [];
    for p = 1:numel(pipStats)
        cp = pipStats(p).Centroid;
        rp = pipStats(p).EquivDiameter / 2;

        cp_mm    = px2mm(cp, tform);
        pEdge_mm = px2mm(cp + [rp, 0], tform);
        diamMM   = 2 * hypot(pEdge_mm(1) - cp_mm(1), pEdge_mm(2) - cp_mm(2));

        if diamMM >= minPipDiamMM && diamMM <= maxPipDiamMM && ...
           pipStats(p).Circularity >= minPipCirc
            pipPtsPx(end+1, :) = cp; %#ok<SAGROW>
        end
    end

    if size(pipPtsPx, 1) < 2
        if showDebug
            fprintf('Candidate %d (%.1fx%.1f mm) rejected: only %d valid pip(s).\n', ...
                    k, lengthMM, widthMM, size(pipPtsPx, 1));
        end
        continue;
    end

    proj = (pipPtsPx - c) * longAxis';
    num1 = sum(proj < 0);
    num2 = sum(proj >= 0);

    if num1 < 1 || num1 > 5 || num2 < 1 || num2 > 5
        warning('Candidate %d ignored: invalid reading [%d|%d].', k, num1, num2);
        continue;
    end

    c1_px = c - (0.5 * a) * longAxis;
    c2_px = c + (0.5 * a) * longAxis;

    center_mm = px2mm(c,     tform);
    c1_mm     = px2mm(c1_px, tform);
    c2_mm     = px2mm(c2_px, tform);

    angle_mm = atan2d(c2_mm(2) - c1_mm(2), c2_mm(1) - c1_mm(1));

    validCount = validCount + 1;
    dominoes(validCount).id         = validCount;
    dominoes(validCount).num1       = num1;
    dominoes(validCount).num2       = num2;
    dominoes(validCount).center_mm  = center_mm;
    dominoes(validCount).center1_mm = c1_mm;
    dominoes(validCount).center2_mm = c2_mm;
    dominoes(validCount).angle_mm   = angle_mm;
    dominoes(validCount).center_px  = c;
    dominoes(validCount).center1_px = c1_px;
    dominoes(validCount).center2_px = c2_px;
end

%% 5. Visualization
figure('Name', 'Domino Vision Test');
imshow(img); hold on;
title(sprintf('Valid dominoes detected: %d', numel(dominoes)), 'FontSize', 14);
colors = lines(max(1, numel(dominoes)));

for i = 1:numel(dominoes)
    d = dominoes(i);
    col = colors(i, :);

    plot([d.center1_px(1), d.center2_px(1)], [d.center1_px(2), d.center2_px(2)], ...
         '-', 'Color', col, 'LineWidth', 2);
    plot(d.center_px(1), d.center_px(2), 'yx', 'MarkerSize', 14, 'LineWidth', 3);

    text(d.center1_px(1), d.center1_px(2), num2str(d.num1), 'Color', 'w', ...
         'FontWeight', 'bold', 'FontSize', 12, 'BackgroundColor', 'r', 'HorizontalAlignment', 'center');
    text(d.center2_px(1), d.center2_px(2), num2str(d.num2), 'Color', 'w', ...
         'FontWeight', 'bold', 'FontSize', 12, 'BackgroundColor', 'b', 'HorizontalAlignment', 'center');

    label = sprintf('#%d [%d|%d] | (%.1f, %.1f)mm | %.0f deg', ...
                    d.id, d.num1, d.num2, d.center_mm(1), d.center_mm(2), d.angle_mm);
    text(d.center_px(1), d.center_px(2) - 38, label, ...
         'Color', 'y', 'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
end
hold off;

%% 6. Summary Table
if ~isempty(dominoes)
    robotTable = table([dominoes.id]', [dominoes.num1]', [dominoes.num2]', ...
                       vertcat(dominoes.center_mm), [dominoes.angle_mm]', ...
                       'VariableNames', {'ID', 'Num1', 'Num2', 'Center_XY_mm', 'World_Angle_deg'});
    disp(robotTable);
else
    disp('No valid dominoes found. Check lighting or calibration.');
end

function ptsMM = px2mm(ptsPx, tform)
    ptsMM = transformPointsForward(tform, ptsPx);
end
