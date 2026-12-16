clear; clc; close all;
load('calib_camara.mat', 'cameraParams');

% 1. Capturar foto e remover distorção da lente
if ispc
    vid = videoinput('winvideo', 1, 'YUY2_640x480');
    set(vid, 'ReturnedColorspace', 'rgb');
    img = getsnapshot(vid);
    delete(vid);
else
    cam = webcam(2);
    img = snapshot(cam);
    clear cam;
end
imgCorrigida = undistortImage(img, cameraParams);

% 2. Detetar automaticamente todos os cantos interiores do xadrez
[imagePoints, boardSize] = detectCheckerboardPoints(imgCorrigida);
if isempty(imagePoints)
    error('Tabuleiro não detetado! Verifica a iluminação e se todos os quadrados estão visíveis.');
end

numPts = size(imagePoints, 1);
nLin = boardSize(1) - 1;
idxCantos = [1, nLin, numPts - nLin + 1, numPts];
ptsImagem = imagePoints(idxCantos, :);

% 3. Desenhar os 4 cantos extremos numerados (P1 a P4)
figure('Name', 'Pontos de Calibração');
imshow(imgCorrigida); hold on;
plot(imagePoints(:,1), imagePoints(:,2), 'g.', 'MarkerSize', 10);
for k = 1:4
    plot(ptsImagem(k,1), ptsImagem(k,2), 'ro', 'MarkerSize', 14, 'LineWidth', 2);
    text(ptsImagem(k,1)+10, ptsImagem(k,2), sprintf('P%d', k), ...
        'Color', 'yellow', 'FontSize', 14, 'FontWeight', 'bold', 'BackgroundColor', 'black');
end
title('NÃO MEXAS NO TABULEIRO! Toca com a garra fechada em P1, P2, P3 e P4.');

save('temp_cantos_xadrez.mat', 'ptsImagem');