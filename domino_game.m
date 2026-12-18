function domino_game()
% DOMINO_GAME Interactive domino game between a human player and a Fanuc M-6iB robot.
%   Integrates computer vision (60x30x30 mm dominoes, values 1..5), camera/table
%   calibration (calibration/camera_calib.mat, calibration/table_homography.mat),
%   and robot motion control via fanuctoolbox/.
%
%   Horizontal image split (X axis):
%     - Left half:  Available pieces (piece bank)
%     - Right half: Assembly board (game chain, strictly horizontal along robot Y)

    clc;
    close all;

    repoDir = fileparts(mfilename('fullpath'));
    addpath(fullfile(repoDir, 'fanuctoolbox'));

    %% 1. Load calibration files
    [cameraParams, tform, tableData] = loadCalibrations(repoDir);
    cfg = createConfig(tableData);

    %% 2. Connect to Fanuc and run mandatory initial joint move
    robCOMM = [];
    cleanupObj = []; %#ok<NASGU>
    retract = struct('useJoints', false, ...
                     'joints', zeros(1, 6), ...
                     'j6Neutral', cfg.rBase, ...
                     'cart', [cfg.retractCartXYZ, cfg.wVertical, cfg.pVertical, cfg.rBase]);

    if ~cfg.simulationMode
        fprintf('Connecting to Fanuc controller (%s:%d)...\n', cfg.robotIP, cfg.robotPort);
        robCOMM = Comm_Open(cfg.robotPort, cfg.robotIP);
        cleanupObj = onCleanup(@() safeCloseComm(robCOMM));

        jInit = Get_Joints(robCOMM);
        posInit = Get_Cart_Abs(robCOMM);
        if isempty(jInit) || numel(jInit) ~= 6 || isempty(posInit) || size(posInit, 1) < 2
            error('domino_game:RobotReadFailed', ...
                  'Failed to read initial joints or Cartesian pose from the Fanuc controller.');
        end

        % Neutral untwisted J6 within [-180, +180] deg to protect pneumatic air hoses
        j6Neutral = wrapAngle180(jInit(6));
        jStart = jInit;
        jStart(6) = j6Neutral;

        % Mandatory in RobCOMM: execute a Joint move first before Cartesian moves
        moveJointsSafe(robCOMM, jStart, cfg);

        % Lift vertically if needed and park outside the camera FOV with neutral J6
        retract = configureRetractPose(robCOMM, jStart, posInit, tform, cameraParams, cfg);
        retractOutOfView(robCOMM, retract, cfg);
    else
        fprintf('[SIMULATION MODE] Running without physical Fanuc connection.\n');
    end

    %% 3. Main turn loop
    fprintf('\n======================================================\n');
    fprintf('                FANUC DOMINO GAME                     \n');
    fprintf('  Left Half:  Available pieces (bank)                 \n');
    fprintf('  Right Half: Assembly board                          \n');
    fprintf('======================================================\n\n');

    hFig = [];

    while true
        commandwindow;
        cmd = input('Make your move and press [ENTER] for the robot turn (or "q" to quit): ', 's');
        if strcmpi(strtrim(cmd), 'q')
            fprintf('Game ended by user.\n');
            break;
        end

        % 3.1 Capture undistorted frame and split horizontally in X
        img = captureCalibratedImage(cameraParams, cfg);
        [imgH, imgW, ~] = size(img);
        midX = floor(imgW / 2);

        imgLeft  = img(:, 1:midX, :);
        imgRight = img(:, midX+1:end, :);

        % 3.2 Computer vision on both halves
        [availablePieces, leftDominoes] = detectLeftPieces(imgLeft, 0, tform, cfg);
        [openEnds, endsInfo, rightDominoes] = detectRightOpenEnds(imgRight, midX, tform, cfg);

        fprintf('\n--- Detected Board State ---\n');
        if isempty(availablePieces)
            fprintf('Left Half: no valid pieces detected.\n');
        else
            fprintf('Left Half (%d available piece(s)):\n', height(availablePieces));
            disp(availablePieces);
        end

        if isempty(openEnds)
            fprintf('Right Half: empty board [].\n');
        else
            fprintf('Right Half (%d piece(s)): open ends = [%d, %d].\n', ...
                    numel(rightDominoes), openEnds(1), openEnds(2));
        end

        if isempty(availablePieces)
            hFig = updateVisualization(hFig, img, midX, leftDominoes, rightDominoes, ...
                                       openEnds, [], cfg);
            fprintf('[WARNING] No available pieces detected on the left half. Press [ENTER] to retry or "q" to quit.\n\n');
            continue;
        end

        % 3.3 Robot decision and placement planning
        [movePlan, hasValidMove, hasMatchingValue] = selectAndPlanMove( ...
            availablePieces, openEnds, endsInfo, rightDominoes, ...
            [imgH, imgW], midX, tform, robCOMM, cfg);

        hFig = updateVisualization(hFig, img, midX, leftDominoes, rightDominoes, ...
                                   openEnds, movePlan, cfg);

        if ~hasValidMove
            if ~hasMatchingValue
                fprintf('[ROBOT] No compatible piece for [%d, %d]. Passing turn! Press [ENTER] to continue.\n\n', ...
                        openEnds(1), openEnds(2));
            else
                fprintf('[ROBOT] Matching piece(s) exist, but no valid space/reach on the board. Passing turn!\n\n');
            end
            continue;
        end

        fprintf('[ROBOT] Selected piece: [%d | %d] (ID %d)\n', ...
                movePlan.piece.ValueA, movePlan.piece.ValueB, movePlan.piece.ID);
        fprintf('        Pick  (Left):  Px=(%.1f, %.1f) -> Table=(%.1f, %.1f) mm | Ang=%.1f deg | R=%.1f deg\n', ...
                movePlan.piece.X_px, movePlan.piece.Y_px, movePlan.X_pick, movePlan.Y_pick, ...
                movePlan.piece.Angle, movePlan.R_pick);
        if isempty(openEnds)
            fprintf('        Place (Right): Initial piece [%d|%d] at start pose -> Table=(%.3f, %.3f) mm | Ang=%.1f deg | R=%.1f deg\n', ...
                    movePlan.piece.ValueA, movePlan.piece.ValueB, ...
                    movePlan.X_place, movePlan.Y_place, movePlan.anglePlace, movePlan.R_place);
        else
            fprintf('        Place (Right): Docking at open end %d -> Table=(%.1f, %.1f) mm | Ang=%.1f deg | R=%.1f deg\n', ...
                    movePlan.targetEnd, movePlan.X_place, movePlan.Y_place, movePlan.anglePlace, movePlan.R_place);
        end

        % 3.4 Execute Pick & Place with fanuctoolbox
        if ~cfg.simulationMode
            executePickAndPlaceFanuc(robCOMM, movePlan, retract, cfg);
        else
            fprintf('[SIMULATION MODE] Pick & Place simulated successfully.\n');
        end
        fprintf('------------------------------------------------------\n\n');
    end
end

%% ==================== CONFIGURATION & CALIBRATION ====================

function [cameraParams, tform, tableData] = loadCalibrations(repoDir)
% Loads calibration/camera_calib.mat and calibration/table_homography.mat.
    camPath   = fullfile(repoDir, 'calibration', 'camera_calib.mat');
    tablePath = fullfile(repoDir, 'calibration', 'table_homography.mat');

    if ~isfile(camPath)
        error('domino_game:MissingFile', 'File not found: %s', camPath);
    end
    if ~isfile(tablePath)
        error('domino_game:MissingFile', 'File not found: %s', tablePath);
    end

    camData   = load(camPath);
    tableData = load(tablePath);

    if isfield(camData, 'cameraParams')
        cameraParams = camData.cameraParams;
    elseif isfield(tableData, 'cameraParams')
        cameraParams = tableData.cameraParams;
    else
        error('domino_game:MissingVariable', 'Variable cameraParams not found in camera_calib.mat.');
    end

    if ~isfield(tableData, 'tform')
        error('domino_game:MissingVariable', 'Variable tform not found in table_homography.mat.');
    end
    tform = tableData.tform;
end

function cfg = createConfig(tableData)
% Builds the configuration struct from calibrated table heights and vision settings.
    cfg = struct();

    % Fanuc controller connection
    cfg.simulationMode = false;         % Set true to test vision & planning without moving the robot
    cfg.robotIP        = '192.168.0.230';
    cfg.robotPort      = 4900;

    % Gripper heights & orientation (supports both English and legacy .mat field names)
    cfg.zDominoTop    = getFieldOrDefault(tableData, {'Z_domino_top', 'Z_topo_domino'}, 109.444);
    zSafeCalib        = getFieldOrDefault(tableData, {'Z_safe', 'Z_seguranca'},         169.444);
    cfg.zSafe         = max(zSafeCalib, cfg.zDominoTop + 90.0); % High horizontal travel (~200 mm)
    cfg.zPick         = getFieldOrDefault(tableData, {'Z_pick', 'Z_agarre'},             94.444);
    cfg.placeZOffsetMM = 1.5;           % Slight release clearance above table
    cfg.zPlace        = cfg.zPick + cfg.placeZOffsetMM;
    cfg.wVertical     = getFieldOrDefault(tableData, {'W_vertical'},                    179.222);
    cfg.pVertical     = getFieldOrDefault(tableData, {'P_vertical'},                     -0.396);
    cfg.rBase         = getFieldOrDefault(tableData, {'R_base'},                        -88.973);

    % Optional 90-deg offset if physical jaws close along domino length (60 mm) instead of width (30 mm)
    cfg.gripperAngleOffsetDeg = 0.0;

    % Speeds, tolerances & timeouts (fanuctoolbox)
    cfg.jointSpeed      = 200;
    cfg.travelSpeed     = 250;
    cfg.approachSpeed   = 70;           % Controlled purely vertical descent/ascent
    cfg.gripperPauseSec = 0.6;
    cfg.moveTimeoutSec  = 120.0;        % Supports low Teach Pendant overrides (e.g. 10-15%)
    cfg.arrivalTolMM    = 4.0;          % Position confirmation tolerance via Get_Cart_Abs
    cfg.retractCartXYZ  = [400.0, 0.0, max(cfg.zSafe + 35.0, 245.0)];

    % Initial piece & start pose (horizontal in image = aligned with robot Y axis)
    cfg.initialPiece        = [5, 5];
    cfg.initialBoardPosMM   = [776.395, 226.375]; % [X, Y] in mm (Z uses calibrated cfg.zPlace)
    cfg.boardAxisAngleDeg   = 90.0;               % 90 deg = along robot Y axis

    % Domino geometry & vision thresholds
    cfg.dominoLengthMM  = 60.0;
    cfg.dominoWidthMM   = 30.0;
    cfg.dominoTolMM     = 12.0;
    cfg.minPipDiamMM    = 4.0;
    cfg.maxPipDiamMM    = 11.0;
    cfg.minPipCirc      = 0.55;
    cfg.minPipValue     = 1;
    cfg.maxPipValue     = 5;
    cfg.minBlobAreaPx   = 400;
    cfg.dockingGapMM    = 4.0;          % Physical/visual gap between docked pieces
    cfg.linkThresholdMM = 52.0;         % Max distance between connected half-domino centers
    cfg.borderMarginPx  = 15;           % Pixel safety margin inside right half
    cfg.showVisionDebug = false;
end

function val = getFieldOrDefault(s, fieldNames, defaultVal)
    for k = 1:numel(fieldNames)
        name = fieldNames{k};
        if isfield(s, name) && ~isempty(s.(name))
            val = double(s.(name));
            return;
        end
    end
    val = defaultVal;
end

%% ==================== IMAGE ACQUISITION & COMPUTER VISION ====================

function img = captureCalibratedImage(cameraParams, ~)
% Captures a frame from the external USB camera and removes lens distortion.
    if ispc
        vid = videoinput('winvideo', 1, 'YUY2_640x480');
        set(vid, 'ReturnedColorspace', 'rgb');
        imgRaw = getsnapshot(vid);
        delete(vid);
    else
        cams = webcamlist;
        idxUSB = find(~contains(cams, 'FaceTime', 'IgnoreCase', true), 1);
        camName = cams{idxUSB};
        cam = webcam(camName);
        pause(0.5);
        % Discard initial warmup frames for exposure stability
        for k = 1:3
            imgRaw = snapshot(cam); %#ok<NASGU>
        end
        imgRaw = snapshot(cam);
        clear cam;
    end

    img = undistortImage(imgRaw, cameraParams);
end

function [piecesTable, dominoes] = detectLeftPieces(imgLeft, offsetX, tform, cfg)
% Detects all available dominoes on the left half and returns a table with:
%   ID, ValueA, ValueB, X_px, Y_px, Angle
    dominoes = detectDominoesInRegion(imgLeft, offsetX, tform, cfg);

    if isempty(dominoes)
        piecesTable = table([], [], [], [], [], [], ...
            'VariableNames', {'ID', 'ValueA', 'ValueB', 'X_px', 'Y_px', 'Angle'});
        return;
    end

    centersPx = vertcat(dominoes.center_px);
    piecesTable = table( ...
        [dominoes.id]', ...
        [dominoes.num1]', ...
        [dominoes.num2]', ...
        centersPx(:, 1), ...
        centersPx(:, 2), ...
        [dominoes.angle_mm]', ...
        'VariableNames', {'ID', 'ValueA', 'ValueB', 'X_px', 'Y_px', 'Angle'});
end

function dominoes = detectDominoesInRegion(imgRegion, offsetX, tform, cfg)
% Detects 60x30 mm dominoes on a matte black background, applying offsetX
% before converting pixel coordinates to robot world millimeters via tform.
    dominoes = struct('id', {}, 'num1', {}, 'num2', {}, ...
                      'center_mm', {}, 'center1_mm', {}, 'center2_mm', {}, ...
                      'angle_mm', {}, 'center_px', {}, 'center1_px', {}, 'center2_px', {});

    if isempty(imgRegion)
        return;
    end

    gray = rgb2gray(imgRegion);

    % Global Otsu threshold separates white domino tops from the black matte table
    bwWhite = imbinarize(gray);
    bwWhite = imopen(bwWhite, strel('disk', 1));

    % Fill black pip holes to obtain solid domino silhouettes
    bwSolid = imfill(bwWhite, 'holes');
    bwSolid = bwareaopen(bwSolid, cfg.minBlobAreaPx);

    % Split touching domino blobs if any exist
    bwSolid = splitTouchingBlobs(bwSolid, offsetX, tform, cfg);

    [L, numCandidates] = bwlabel(bwSolid);
    domStats = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');

    rectFactor = sqrt(3) / 2;
    validCount = 0;

    for k = 1:numCandidates
        cLocal = domStats(k).Centroid;
        cFull  = cLocal + [offsetX, 0];
        ori    = domStats(k).Orientation;
        a      = (domStats(k).MajorAxisLength / 2) * rectFactor;
        b      = (domStats(k).MinorAxisLength / 2) * rectFactor;

        longAxis  = [cosd(ori), -sind(ori)];
        shortAxis = [sind(ori),  cosd(ori)];

        % Real-world length & width (mm) via global homography
        [pL1_x, pL1_y] = pixelToTable(cFull(1) - a * longAxis(1),  cFull(2) - a * longAxis(2),  tform);
        [pL2_x, pL2_y] = pixelToTable(cFull(1) + a * longAxis(1),  cFull(2) + a * longAxis(2),  tform);
        lengthMM = hypot(pL2_x - pL1_x, pL2_y - pL1_y);

        [pC1_x, pC1_y] = pixelToTable(cFull(1) - b * shortAxis(1), cFull(2) - b * shortAxis(2), tform);
        [pC2_x, pC2_y] = pixelToTable(cFull(1) + b * shortAxis(1), cFull(2) + b * shortAxis(2), tform);
        widthMM = hypot(pC2_x - pC1_x, pC2_y - pC1_y);

        if abs(lengthMM - cfg.dominoLengthMM) > cfg.dominoTolMM || ...
           abs(widthMM  - cfg.dominoWidthMM)  > cfg.dominoTolMM
            if cfg.showVisionDebug
                fprintf('[Vision] Candidate %d rejected (%.1f x %.1f mm)\n', k, lengthMM, widthMM);
            end
            continue;
        end

        % Isolate black pips inside this domino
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
            cpFull = pipStats(p).Centroid + [offsetX, 0];
            rp = pipStats(p).EquivDiameter / 2;

            [cp_x, cp_y]     = pixelToTable(cpFull(1), cpFull(2), tform);
            [edge_x, edge_y] = pixelToTable(cpFull(1) + rp, cpFull(2), tform);
            diamMM = 2 * hypot(edge_x - cp_x, edge_y - cp_y);

            if diamMM >= cfg.minPipDiamMM && diamMM <= cfg.maxPipDiamMM && ...
               pipStats(p).Circularity >= cfg.minPipCirc
                pipPtsPx(end+1, :) = cpFull; %#ok<AGROW>
            end
        end

        if size(pipPtsPx, 1) < 2
            continue;
        end

        proj = (pipPtsPx - cFull) * longAxis';
        num1 = sum(proj < 0);
        num2 = sum(proj >= 0);

        if num1 < cfg.minPipValue || num1 > cfg.maxPipValue || ...
           num2 < cfg.minPipValue || num2 > cfg.maxPipValue
            if cfg.showVisionDebug
                fprintf('[Vision] Candidate %d out-of-range reading [%d|%d]\n', k, num1, num2);
            end
            continue;
        end

        c1_px = cFull - (0.5 * a) * longAxis;
        c2_px = cFull + (0.5 * a) * longAxis;

        [cx_mm, cy_mm]   = pixelToTable(cFull(1), cFull(2), tform);
        [c1x_mm, c1y_mm] = pixelToTable(c1_px(1), c1_px(2), tform);
        [c2x_mm, c2y_mm] = pixelToTable(c2_px(1), c2_px(2), tform);

        angle_mm = atan2d(c2y_mm - c1y_mm, c2x_mm - c1x_mm);

        validCount = validCount + 1;
        dominoes(validCount).id         = validCount;
        dominoes(validCount).num1       = num1;
        dominoes(validCount).num2       = num2;
        dominoes(validCount).center_mm  = [cx_mm, cy_mm];
        dominoes(validCount).center1_mm = [c1x_mm, c1y_mm];
        dominoes(validCount).center2_mm = [c2x_mm, c2y_mm];
        dominoes(validCount).angle_mm   = angle_mm;
        dominoes(validCount).center_px  = cFull;
        dominoes(validCount).center1_px = c1_px;
        dominoes(validCount).center2_px = c2_px;
    end
end

function bwSplit = splitTouchingBlobs(bwSolid, offsetX, tform, cfg)
% Attempts to split oversized connected blobs (e.g., two dominoes pushed flush together).
    bwSplit = bwSolid;
    [L, n] = bwlabel(bwSolid);
    if n == 0
        return;
    end

    stats = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');
    rectFactor = sqrt(3) / 2;

    for k = 1:n
        cFull = stats(k).Centroid + [offsetX, 0];
        ori   = stats(k).Orientation;
        a     = (stats(k).MajorAxisLength / 2) * rectFactor;
        b     = (stats(k).MinorAxisLength / 2) * rectFactor;

        longAxis  = [cosd(ori), -sind(ori)];
        shortAxis = [sind(ori),  cosd(ori)];

        [pL1_x, pL1_y] = pixelToTable(cFull(1) - a * longAxis(1),  cFull(2) - a * longAxis(2),  tform);
        [pL2_x, pL2_y] = pixelToTable(cFull(1) + a * longAxis(1),  cFull(2) + a * longAxis(2),  tform);
        lengthMM = hypot(pL2_x - pL1_x, pL2_y - pL1_y);

        [pC1_x, pC1_y] = pixelToTable(cFull(1) - b * shortAxis(1), cFull(2) - b * shortAxis(2), tform);
        [pC2_x, pC2_y] = pixelToTable(cFull(1) + b * shortAxis(1), cFull(2) + b * shortAxis(2), tform);
        widthMM = hypot(pC2_x - pC1_x, pC2_y - pC1_y);

        if lengthMM <= cfg.dominoLengthMM + cfg.dominoTolMM && ...
           widthMM  <= cfg.dominoWidthMM  + cfg.dominoTolMM
            continue;
        end

        blobMask = (L == k);
        didSplit = false;

        for r = [3, 5]
            cand = imopen(blobMask, strel('disk', r));
            cand = bwareaopen(cand, cfg.minBlobAreaPx);
            [~, nSub] = bwlabel(cand);
            if nSub >= 2
                bwSplit(blobMask) = false;
                bwSplit = bwSplit | cand;
                didSplit = true;
                break;
            end
        end

        % Collinear pair pushed flush end-to-end (~120x30 mm): bisect along midpoint
        if ~didSplit && abs(lengthMM - 2 * cfg.dominoLengthMM) <= 2 * cfg.dominoTolMM && ...
           abs(widthMM - cfg.dominoWidthMM) <= cfg.dominoTolMM
            [ys, xs] = find(blobMask);
            cLocal = stats(k).Centroid;
            proj = (xs - cLocal(1)) * longAxis(1) + (ys - cLocal(2)) * longAxis(2);
            cut = abs(proj) <= 1.5;
            cutIdx = sub2ind(size(bwSplit), ys(cut), xs(cut));
            bwSplit(cutIdx) = false;
        end
    end
end

%% ==================== BOARD CHAIN RECONSTRUCTION (RIGHT HALF) ====================

function [openEnds, endsInfo, rightDominoes] = detectRightOpenEnds(imgRight, offsetX, tform, cfg)
% Analyzes the horizontal chain on the right half and returns:
%   - openEnds: [end1, end2] or [] if the board is empty
%   - endsInfo: 2-element struct array with value, half_center_mm, out_dir_mm, half_center_px
    rightDominoes = detectDominoesInRegion(imgRight, offsetX, tform, cfg);
    n = numel(rightDominoes);

    if n == 0
        openEnds = [];
        endsInfo = struct([]);
        return;
    end

    if n == 1
        d = rightDominoes(1);
        u12 = normalizeVec(d.center2_mm - d.center1_mm);
        endsInfo = [ ...
            makeEndStruct(1, d.num1, d.center1_mm, -u12, d.center1_px), ...
            makeEndStruct(1, d.num2, d.center2_mm,  u12, d.center2_px) ...
        ];
        openEnds = [d.num1, d.num2];
        return;
    end

    % Build candidate links between half-dominoes of distinct pieces
    edges = struct('i', {}, 'j', {}, 'a', {}, 'b', {}, 'dist', {});
    for i = 1:(n - 1)
        ci = {rightDominoes(i).center1_mm, rightDominoes(i).center2_mm};
        for j = (i + 1):n
            cj = {rightDominoes(j).center1_mm, rightDominoes(j).center2_mm};
            bestDist = inf;
            bestA = 1;
            bestB = 1;
            for a = 1:2
                for b = 1:2
                    distAB = norm(ci{a} - cj{b});
                    if distAB < bestDist
                        bestDist = distAB;
                        bestA = a;
                        bestB = b;
                    end
                end
            end
            if bestDist <= cfg.linkThresholdMM
                idx = numel(edges) + 1;
                edges(idx).i = i;
                edges(idx).j = j;
                edges(idx).a = bestA;
                edges(idx).b = bestB;
                edges(idx).dist = bestDist;
            end
        end
    end

    % Sort ascending by distance and build a linear spanning path (degree <= 2)
    if ~isempty(edges)
        [~, order] = sort([edges.dist]);
        edges = edges(order);
    end

    compId = 1:n;
    halfUsed = false(n, 2);
    degree = zeros(n, 1);
    linkedHalf = zeros(n, 1);

    for k = 1:numel(edges)
        e = edges(k);
        if compId(e.i) == compId(e.j)
            continue;
        end
        if halfUsed(e.i, e.a) || halfUsed(e.j, e.b)
            continue;
        end
        if degree(e.i) >= 2 || degree(e.j) >= 2
            continue;
        end

        oldComp = compId(e.j);
        newComp = compId(e.i);
        compId(compId == oldComp) = newComp;

        halfUsed(e.i, e.a) = true;
        halfUsed(e.j, e.b) = true;
        degree(e.i) = degree(e.i) + 1;
        degree(e.j) = degree(e.j) + 1;

        linkedHalf(e.i) = e.a;
        linkedHalf(e.j) = e.b;
    end

    % Select the largest connected component
    uniqueComps = unique(compId);
    bestComp = uniqueComps(1);
    bestSize = 0;
    for c = uniqueComps
        sz = sum(compId == c);
        if sz > bestSize
            bestSize = sz;
            bestComp = c;
        end
    end

    members = find(compId == bestComp);
    if numel(members) == 1
        d = rightDominoes(members(1));
        u12 = normalizeVec(d.center2_mm - d.center1_mm);
        endsInfo = [ ...
            makeEndStruct(members(1), d.num1, d.center1_mm, -u12, d.center1_px), ...
            makeEndStruct(members(1), d.num2, d.center2_mm,  u12, d.center2_px) ...
        ];
        openEnds = [d.num1, d.num2];
        return;
    end

    endNodes = members(degree(members) == 1);
    if numel(endNodes) ~= 2
        maxD = -1;
        endNodes = [members(1), members(end)];
        for ii = 1:numel(members)
            for jj = (ii + 1):numel(members)
                distIJ = norm(rightDominoes(members(ii)).center_mm - rightDominoes(members(jj)).center_mm);
                if distIJ > maxD
                    maxD = distIJ;
                    endNodes = [members(ii), members(jj)];
                end
            end
        end
    end

    endsInfo = repmat(makeEndStruct(0, 0, [0, 0], [0, 1], [0, 0]), 1, 2);
    for p = 1:2
        domIdx = endNodes(p);
        d = rightDominoes(domIdx);
        aUsed = linkedHalf(domIdx);
        if aUsed == 0
            aUsed = 1;
        end
        aFree = 3 - aUsed;

        [valFree, cFreeMM, cFreePx] = getDominoHalf(d, aFree);
        [~, cUsedMM, ~] = getDominoHalf(d, aUsed);

        outDir = normalizeVec(cFreeMM - cUsedMM);
        endsInfo(p) = makeEndStruct(domIdx, valFree, cFreeMM, outDir, cFreePx);
    end

    openEnds = [endsInfo(1).value, endsInfo(2).value];
end

function endInfo = makeEndStruct(domIdx, value, halfCenterMM, outDirMM, halfCenterPx)
    endInfo = struct( ...
        'domIdx', domIdx, ...
        'value', value, ...
        'half_center_mm', halfCenterMM, ...
        'out_dir_mm', outDirMM, ...
        'half_center_px', halfCenterPx);
end

function [val, cMM, cPx] = getDominoHalf(d, halfIdx)
    if halfIdx == 1
        val = d.num1;
        cMM = d.center1_mm;
        cPx = d.center1_px;
    else
        val = d.num2;
        cMM = d.center2_mm;
        cPx = d.center2_px;
    end
end

%% ==================== DECISION LOGIC & POSE PLANNING ====================

function [movePlan, hasValidMove, hasMatchingValue] = selectAndPlanMove( ...
    piecesTable, openEnds, endsInfo, rightDominoes, imgSize, midX, tform, robCOMM, cfg)
% Plans the robot move strictly in a horizontal line along the robot Y axis:
%   - Empty board []: picks [5|5] (or random fallback) and places at [776.395, 226.375] at 90 deg.
%   - Non-empty board: filters pieces matching openEnds, chooses randomly among valid
%     candidates, and docks in-line along +Y or -Y with matching values adjacent.

    movePlan = [];
    hasValidMove = false;
    hasMatchingValue = false;

    %% Case 1: Empty board -> pick [5|5] and place at initial pose along Y
    if isempty(openEnds)
        hasMatchingValue = true;
        v1 = cfg.initialPiece(1);
        v2 = cfg.initialPiece(2);

        initIdx = find((piecesTable.ValueA == v1 & piecesTable.ValueB == v2) | ...
                       (piecesTable.ValueA == v2 & piecesTable.ValueB == v1));

        allRandom = randperm(height(piecesTable));
        if ~isempty(initIdx)
            initIdx = initIdx(randperm(numel(initIdx)));
            remaining = setdiff(allRandom, initIdx, 'stable');
            pieceOrder = [initIdx(:)', remaining(:)'];
        else
            fprintf('[WARNING] Initial piece [%d|%d] not found on the left half; picking a random available piece.\n', v1, v2);
            pieceOrder = allRandom;
        end

        X_place = cfg.initialBoardPosMM(1);
        Y_place = cfg.initialBoardPosMM(2);
        anglePlace = cfg.boardAxisAngleDeg; % 90 deg = along robot Y axis
        targetPx = transformPointsInverse(tform, [X_place, Y_place]);

        for idx = pieceOrder
            piece = piecesTable(idx, :);
            [X_pick, Y_pick] = pixelToTable(piece.X_px, piece.Y_px, tform);
            [R_pick, R_place, useWpRBase] = computeGripperAngles(piece.Angle, anglePlace, cfg);

            if checkPickPlaceReach(robCOMM, X_pick, Y_pick, R_pick, X_place, Y_place, R_place, cfg)
                movePlan = buildMovePlanStruct(piece, [], X_pick, Y_pick, R_pick, ...
                                               X_place, Y_place, R_place, anglePlace, ...
                                               [0, 1], targetPx, useWpRBase, tform);
                hasValidMove = true;
                return;
            end
        end
        return;
    end

    %% Case 2: Board has pieces -> filter compatible pieces and dock strictly along Y
    p1 = openEnds(1);
    p2 = openEnds(2);

    matchesP1 = (piecesTable.ValueA == p1) | (piecesTable.ValueB == p1);
    matchesP2 = (piecesTable.ValueA == p2) | (piecesTable.ValueB == p2);
    validIdx = find(matchesP1 | matchesP2);

    if isempty(validIdx)
        return;
    end
    hasMatchingValue = true;

    pairs = [];
    for k = 1:numel(validIdx)
        pIdx = validIdx(k);
        piece = piecesTable(pIdx, :);
        for e = 1:numel(endsInfo)
            endVal = endsInfo(e).value;
            if piece.ValueA == endVal || piece.ValueB == endVal
                pairs(end+1, :) = [pIdx, e]; %#ok<AGROW>
            end
        end
    end

    if isempty(pairs)
        return;
    end

    pairOrder = randperm(size(pairs, 1));

    for m = pairOrder
        pIdx = pairs(m, 1);
        eIdx = pairs(m, 2);
        piece = piecesTable(pIdx, :);
        endInfo = endsInfo(eIdx);

        [X_pick, Y_pick] = pixelToTable(piece.X_px, piece.Y_px, tform);

        % Strictly horizontal straight-line docking along robot Y (+Y or -Y)
        signY = 1.0;
        if endInfo.out_dir_mm(2) < 0
            signY = -1.0;
        end
        placeDir = [0.0, signY];

        dockHalfCenterMM = endInfo.half_center_mm + ...
                           (cfg.dominoWidthMM + cfg.dockingGapMM) * placeDir;
        newCenterMM = dockHalfCenterMM + (cfg.dominoLengthMM / 4) * placeDir;

        % Orient domino to +90 or -90 deg so the matching number faces the open end
        if piece.ValueA == endInfo.value && piece.ValueB ~= endInfo.value
            anglePlace = atan2d(placeDir(2), placeDir(1));
        elseif piece.ValueB == endInfo.value && piece.ValueA ~= endInfo.value
            anglePlace = atan2d(-placeDir(2), -placeDir(1));
        else
            % Matching double: also placed horizontally in-line
            anglePlace = atan2d(placeDir(2), placeDir(1));
        end

        if ~isInsideRightZone(newCenterMM, anglePlace, imgSize, midX, tform, cfg)
            continue;
        end
        if hasOverlap(newCenterMM, rightDominoes, endInfo.domIdx, cfg)
            continue;
        end

        [R_pick, R_place, useWpRBase] = computeGripperAngles(piece.Angle, anglePlace, cfg);

        if ~checkPickPlaceReach(robCOMM, X_pick, Y_pick, R_pick, ...
                                newCenterMM(1), newCenterMM(2), R_place, cfg)
            continue;
        end

        targetPx = transformPointsInverse(tform, newCenterMM);
        movePlan = buildMovePlanStruct(piece, endInfo.value, X_pick, Y_pick, R_pick, ...
                                       newCenterMM(1), newCenterMM(2), R_place, ...
                                       anglePlace, placeDir, targetPx, useWpRBase, tform);
        hasValidMove = true;
        return;
    end
end

function movePlan = buildMovePlanStruct(piece, targetEnd, X_pick, Y_pick, R_pick, ...
                                        X_place, Y_place, R_place, anglePlace, placeDir, targetPx, useWpRBase, tform)
    axisVec = [cosd(anglePlace), sind(anglePlace)];
    c1MM = [X_place, Y_place] - 15 * axisVec;
    c2MM = [X_place, Y_place] + 15 * axisVec;
    c1Px = transformPointsInverse(tform, c1MM);
    c2Px = transformPointsInverse(tform, c2MM);

    movePlan = struct( ...
        'piece', piece, ...
        'targetEnd', targetEnd, ...
        'X_pick', X_pick, ...
        'Y_pick', Y_pick, ...
        'R_pick', R_pick, ...
        'X_place', X_place, ...
        'Y_place', Y_place, ...
        'R_place', R_place, ...
        'anglePlace', anglePlace, ...
        'placeDir', placeDir, ...
        'targetPx', targetPx, ...
        'useWaypointRBase', useWpRBase, ...
        'c1Px', c1Px, ...
        'c2Px', c2Px);
end

function ok = isInsideRightZone(centerMM, angleDeg, imgSize, midX, tform, cfg)
% Verifies that all 4 corners of the target domino stay inside the right half with margin.
    imgH = imgSize(1);
    imgW = imgSize(2);

    longAxis  = [cosd(angleDeg), sind(angleDeg)];
    shortAxis = [-longAxis(2), longAxis(1)];

    cornersMM = [
        centerMM + 30 * longAxis + 15 * shortAxis;
        centerMM + 30 * longAxis - 15 * shortAxis;
        centerMM - 30 * longAxis + 15 * shortAxis;
        centerMM - 30 * longAxis - 15 * shortAxis
    ];

    cornersPx = transformPointsInverse(tform, cornersMM);
    m = cfg.borderMarginPx;

    ok = all(cornersPx(:, 1) >= (midX + m)) && ...
         all(cornersPx(:, 1) <= (imgW - m)) && ...
         all(cornersPx(:, 2) >= m) && ...
         all(cornersPx(:, 2) <= (imgH - m));
end

function collides = hasOverlap(newCenterMM, rightDominoes, endDomIdx, cfg)
% Ensures safe clearance between the new piece and existing pieces on the board.
    collides = false;
    if isempty(rightDominoes)
        return;
    end

    for k = 1:numel(rightDominoes)
        d = rightDominoes(k);
        if norm(newCenterMM - d.center_mm) < (cfg.dominoLengthMM - 10.0)
            collides = true;
            return;
        end
        if k ~= endDomIdx
            if norm(newCenterMM - d.center1_mm) < 38.0 || ...
               norm(newCenterMM - d.center2_mm) < 38.0
                collides = true;
                return;
            end
        end
    end
end

function [R_pick, R_place, useWaypointRBase] = computeGripperAngles(pickWorldAngle, placeWorldAngle, cfg)
% Chooses between 0-deg and 180-deg symmetric grip orientations to minimize cumulative
% J6 wrist twist (d1 + d2) during MOVL so pneumatic hoses never over-twist.
    R1_a = wrapAngle180(cfg.rBase + pickWorldAngle  + cfg.gripperAngleOffsetDeg);
    R2_a = wrapAngle180(cfg.rBase + placeWorldAngle + cfg.gripperAngleOffsetDeg);

    R1_b = wrapAngle180(R1_a + 180.0);
    R2_b = wrapAngle180(R2_a + 180.0);

    d1_a = wrapAngle180(R1_a - cfg.rBase);
    d2_a = wrapAngle180(R2_a - R1_a);
    costA = max(abs(d1_a), abs(d1_a + d2_a));

    d1_b = wrapAngle180(R1_b - cfg.rBase);
    d2_b = wrapAngle180(R2_b - R1_b);
    costB = max(abs(d1_b), abs(d1_b + d2_b));

    if costA <= costB
        R_pick  = R1_a;
        R_place = R2_a;
        cumTwist = abs(d1_a + d2_a);
    else
        R_pick  = R1_b;
        R_place = R2_b;
        cumTwist = abs(d1_b + d2_b);
    end

    % Insert mid-flight R_base reset at Z_safe if direct MOVL would twist > 170 deg
    useWaypointRBase = (cumTwist > 170.0);
end

function ok = checkPickPlaceReach(robCOMM, X_pick, Y_pick, R_pick, X_place, Y_place, R_place, cfg)
% Queries the Fanuc controller via Check_Pos to verify reachability of pick & place poses.
    if cfg.simulationMode || isempty(robCOMM)
        ok = true;
        return;
    end

    stPickSafe  = strtrim(Check_Pos(robCOMM, X_pick,  Y_pick,  cfg.zSafe,  cfg.wVertical, cfg.pVertical, R_pick));
    stPick      = strtrim(Check_Pos(robCOMM, X_pick,  Y_pick,  cfg.zPick,  cfg.wVertical, cfg.pVertical, R_pick));
    stPlaceSafe = strtrim(Check_Pos(robCOMM, X_place, Y_place, cfg.zSafe,  cfg.wVertical, cfg.pVertical, R_place));
    stPlace     = strtrim(Check_Pos(robCOMM, X_place, Y_place, cfg.zPlace, cfg.wVertical, cfg.pVertical, R_place));

    ok = ~isempty(stPickSafe)  && ~contains(stPickSafe,  'NOK', 'IgnoreCase', true) && ...
         ~isempty(stPick)      && ~contains(stPick,      'NOK', 'IgnoreCase', true) && ...
         ~isempty(stPlaceSafe) && ~contains(stPlaceSafe, 'NOK', 'IgnoreCase', true) && ...
         ~isempty(stPlace)     && ~contains(stPlace,     'NOK', 'IgnoreCase', true);
end

%% ==================== HOMOGRAPHY & GEOMETRY UTILITIES ====================

function [x_mm, y_mm] = pixelToTable(x_px, y_px, tform)
% Converts full-frame pixel coordinates to robot world millimeters.
    ptsMM = transformPointsForward(tform, [x_px(:), y_px(:)]);
    x_mm = ptsMM(:, 1);
    y_mm = ptsMM(:, 2);
end

function u = normalizeVec(v)
    n = norm(v);
    if n < 1e-9
        u = [1, 0];
    else
        u = v / n;
    end
end

function a = wrapAngle180(ang)
    a = mod(ang + 180.0, 360.0) - 180.0;
end

%% ==================== FANUC EXECUTION (FANUCTOOLBOX) ====================

function retract = configureRetractPose(robCOMM, jInit, posInit, tform, cameraParams, cfg)
% Sets up a high-Z retract pose outside the camera FOV and stores the untwisted J6 angle.
    j6Neutral = wrapAngle180(jInit(6));
    retract = struct('useJoints', false, ...
                     'joints', jInit, ...
                     'j6Neutral', j6Neutral, ...
                     'cart', [cfg.retractCartXYZ, cfg.wVertical, cfg.pVertical, cfg.rBase]);

    % Lift purely vertically first if starting below Z_safe
    if posInit(1, 3) < cfg.zSafe - 2.0
        moveCartAbsSafe(robCOMM, posInit(1, 1), posInit(1, 2), cfg.zSafe, ...
                        posInit(2, 1), posInit(2, 2), posInit(2, 3), cfg.approachSpeed, cfg);
    end

    imgSize   = cameraParams.ImageSize; % [height, width]
    calibH    = imgSize(1);
    calibW    = imgSize(2);

    posPx = transformPointsInverse(tform, posInit(1, 1:2));
    margin = 30;
    insideFOV = posPx(1) >= -margin && posPx(1) <= (calibW + margin) && ...
                posPx(2) >= -margin && posPx(2) <= (calibH + margin);

    if ~insideFOV && posInit(1, 3) >= cfg.zSafe - 2.0
        retract.useJoints = true;
        retract.joints = jInit;
        retract.joints(6) = j6Neutral;
        retract.cart = [posInit(1, 1), posInit(1, 2), max(posInit(1, 3), cfg.zSafe), ...
                        cfg.wVertical, cfg.pVertical, cfg.rBase];
    else
        st = strtrim(Check_Pos(robCOMM, retract.cart(1), retract.cart(2), retract.cart(3), ...
                               retract.cart(4), retract.cart(5), retract.cart(6)));
        if isempty(st) || contains(st, 'NOK', 'IgnoreCase', true)
            retract.cart(1) = posInit(1, 1);
            retract.cart(2) = posInit(1, 2);
            retract.cart(3) = max(posInit(1, 3), cfg.zSafe + 35.0);
        end
    end
end

function executePickAndPlaceFanuc(robCOMM, movePlan, retract, cfg)
% Safe portal (inverted-U) Pick & Place trajectory:
%   - Always rises vertically to Z_safe before any horizontal travel;
%   - Positions directly above target at Z_safe before descending vertically;
%   - Confirms physical arrival via Get_Cart_Abs before actuating the gripper;
%   - Unwinds J6 back to j6Neutral in mid-air after releasing the piece.
    W = cfg.wVertical;
    P = cfg.pVertical;

    liftVerticallyIfLow(robCOMM, cfg);

    % --- 1. PICK (Left Half) ---
    Gripper_Open(robCOMM, 1);
    pause(cfg.gripperPauseSec);

    moveCartAbsSafe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zSafe, W, P, movePlan.R_pick, cfg.travelSpeed,   cfg);
    moveCartAbsSafe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zPick, W, P, movePlan.R_pick, cfg.approachSpeed, cfg);
    pause(0.2);

    Gripper_Close(robCOMM, 1);
    pause(cfg.gripperPauseSec);

    moveCartAbsSafe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zSafe, W, P, movePlan.R_pick, cfg.approachSpeed, cfg);

    % --- 2. PLACE (Right Half) ---
    if movePlan.useWaypointRBase
        xMid = 0.5 * (movePlan.X_pick + movePlan.X_place);
        yMid = 0.5 * (movePlan.Y_pick + movePlan.Y_place);
        moveCartAbsSafe(robCOMM, xMid, yMid, cfg.zSafe, W, P, cfg.rBase, cfg.travelSpeed, cfg);
    end

    moveCartAbsSafe(robCOMM, movePlan.X_place, movePlan.Y_place, cfg.zSafe,  W, P, movePlan.R_place, cfg.travelSpeed,   cfg);
    moveCartAbsSafe(robCOMM, movePlan.X_place, movePlan.Y_place, cfg.zPlace, W, P, movePlan.R_place, cfg.approachSpeed, cfg);
    pause(0.2);

    Gripper_Open(robCOMM, 1);
    pause(cfg.gripperPauseSec);

    moveCartAbsSafe(robCOMM, movePlan.X_place, movePlan.Y_place, cfg.zSafe,  W, P, movePlan.R_place, cfg.approachSpeed, cfg);

    % --- 3. UNWIND J6 PNEUMATIC HOSES & RETRACT OUT OF CAMERA FOV ---
    unwindWristJ6(robCOMM, retract.j6Neutral, cfg);
    retractOutOfView(robCOMM, retract, cfg);
end

function liftVerticallyIfLow(robCOMM, cfg)
% Lifts purely vertically to Z_safe if the tool is currently below Z_safe.
    curPos = Get_Cart_Abs(robCOMM);
    if ~isempty(curPos) && size(curPos, 1) >= 2 && curPos(1, 3) < (cfg.zSafe - 2.0)
        moveCartAbsSafe(robCOMM, curPos(1, 1), curPos(1, 2), cfg.zSafe, ...
                        curPos(2, 1), curPos(2, 2), curPos(2, 3), cfg.approachSpeed, cfg);
    end
end

function unwindWristJ6(robCOMM, j6Neutral, cfg)
% Rotates only Joint 6 in mid-air (at Z_safe) back to its untwisted neutral angle.
    curJoints = Get_Joints(robCOMM);
    if isempty(curJoints) || numel(curJoints) ~= 6
        return;
    end
    if abs(curJoints(6) - j6Neutral) > 2.0
        fprintf('        [WRIST J6] Unwinding pneumatic hoses: %.1f deg -> %.1f deg\n', curJoints(6), j6Neutral);
        targetJoints = curJoints;
        targetJoints(6) = j6Neutral;
        moveJointsSafe(robCOMM, targetJoints, cfg);
    end
end

function moveCartAbsSafe(robCOMM, x, y, z, w, p, r, vel, cfg)
% Flushes stale TCP bytes, executes 16-arg Mov_Cart_Abs, waits for completion,
% and verifies physical arrival via Get_Cart_Abs.
    flushTCPBuffer(robCOMM);
    Mov_Cart_Abs(robCOMM, x, y, z, w, p, r, 0, 1, 1, 0, 0, 0, 1, vel, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:CartMoveFailed', ...
              'Cartesian move to (%.1f, %.1f, %.1f) did not complete successfully.', x, y, z);
    end
    confirmCartesianArrival(robCOMM, [x, y, z], cfg.arrivalTolMM);
end

function moveJointsSafe(robCOMM, j, cfg)
% Flushes stale TCP bytes, executes 10-arg Mov_Joints, and waits for completion.
    flushTCPBuffer(robCOMM);
    Mov_Joints(robCOMM, j(1), j(2), j(3), j(4), j(5), j(6), 0, cfg.jointSpeed, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:JointMoveFailed', ...
              'Joint move did not complete successfully.');
    end
end

function confirmCartesianArrival(robCOMM, targetXYZ, tolMM)
% Confirms via Get_Cart_Abs that the TCP has physically reached targetXYZ and settled.
    t0 = tic;
    prevPos = [];
    while toc(t0) < 5.0
        pos = Get_Cart_Abs(robCOMM);
        if ~isempty(pos) && size(pos, 1) >= 1
            xyz = pos(1, 1:3);
            err = norm(xyz - targetXYZ);
            settled = ~isempty(prevPos) && (norm(xyz - prevPos) < 0.8);
            if err <= tolMM && (settled || err <= 1.5)
                return;
            end
            prevPos = xyz;
        end
        pause(0.12);
    end
end

function flushTCPBuffer(robCOMM)
    if isstruct(robCOMM) && isfield(robCOMM, 'handle') && ...
       ~isempty(robCOMM.handle) && isvalid(robCOMM.handle) && ...
       robCOMM.handle.NumBytesAvailable > 0
        read(robCOMM.handle, robCOMM.handle.NumBytesAvailable);
    end
end

function retractOutOfView(robCOMM, retract, cfg)
% Retracts horizontally at high safe altitude (>= Z_safe) outside camera FOV and resets J6.
    liftVerticallyIfLow(robCOMM, cfg);
    c = retract.cart;
    moveCartAbsSafe(robCOMM, c(1), c(2), c(3), c(4), c(5), c(6), cfg.travelSpeed, cfg);
    if retract.useJoints
        moveJointsSafe(robCOMM, retract.joints, cfg);
    else
        unwindWristJ6(robCOMM, retract.j6Neutral, cfg);
    end
end

function safeCloseComm(robCOMM)
    try
        if isstruct(robCOMM) && isfield(robCOMM, 'handle') && ...
           ~isempty(robCOMM.handle) && isvalid(robCOMM.handle)
            Comm_Close(robCOMM);
            fprintf('Fanuc communication closed safely.\n');
        end
    catch ME
        warning('domino_game:CloseError', 'Error closing communication: %s', ME.message);
    end
end

%% ==================== DEBUG VISUALIZATION ====================

function hFig = updateVisualization(hFig, img, midX, leftDominoes, rightDominoes, openEnds, movePlan, cfg)
    if isempty(hFig) || ~ishandle(hFig)
        hFig = figure('Name', 'Fanuc Domino Game - Vision', 'NumberTitle', 'off');
    end
    figure(hFig);
    imshow(img);
    hold on;

    [imgH, ~, ~] = size(img);
    plot([midX, midX], [1, imgH], 'c--', 'LineWidth', 2);
    text(midX / 2, 22, 'LEFT: Available Pieces', 'Color', 'c', ...
         'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
    text(midX + midX / 2, 22, 'RIGHT: Assembly Board', 'Color', 'c', ...
         'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');

    % Draw available pieces (left half)
    for i = 1:numel(leftDominoes)
        d = leftDominoes(i);
        color = 'y';
        if ~isempty(movePlan) && d.id == movePlan.piece.ID
            color = 'g';
        end
        plot([d.center1_px(1), d.center2_px(1)], [d.center1_px(2), d.center2_px(2)], ...
             '-', 'Color', color, 'LineWidth', 2);
        text(d.center1_px(1), d.center1_px(2), num2str(d.num1), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'r', 'HorizontalAlignment', 'center');
        text(d.center2_px(1), d.center2_px(2), num2str(d.num2), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'b', 'HorizontalAlignment', 'center');
    end

    % Draw current assembly (right half)
    for i = 1:numel(rightDominoes)
        d = rightDominoes(i);
        plot([d.center1_px(1), d.center2_px(1)], [d.center1_px(2), d.center2_px(2)], ...
             'm-', 'LineWidth', 2);
        text(d.center1_px(1), d.center1_px(2), num2str(d.num1), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'r', 'HorizontalAlignment', 'center');
        text(d.center2_px(1), d.center2_px(2), num2str(d.num2), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'b', 'HorizontalAlignment', 'center');
    end

    % Draw planned target placement
    if ~isempty(movePlan)
        plot(movePlan.targetPx(1), movePlan.targetPx(2), 'g+', 'MarkerSize', 14, 'LineWidth', 2);
        plot([movePlan.c1Px(1), movePlan.c2Px(1)], [movePlan.c1Px(2), movePlan.c2Px(2)], ...
             'g-', 'LineWidth', 3);
        text(movePlan.targetPx(1), movePlan.targetPx(2) - 24, ...
             sprintf('TARGET [%d|%d]', movePlan.piece.ValueA, movePlan.piece.ValueB), ...
             'Color', 'g', 'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
    end

    if isempty(openEnds)
        titleStr = sprintf('Empty board [] | Bank pieces: %d', numel(leftDominoes));
    else
        titleStr = sprintf('Open ends: [%d, %d] | Bank pieces: %d', ...
                           openEnds(1), openEnds(2), numel(leftDominoes));
    end
    if cfg.simulationMode
        titleStr = ['[SIMULATION] ' titleStr];
    end
    title(titleStr, 'FontSize', 12);
    hold off;
    drawnow;
end
