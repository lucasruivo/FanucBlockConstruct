clear; clc; close all;
load('homografia_mesa.mat');

% 1. Capturar imagem e remover distorção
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

% 2. Segmentar a face branca do dominó
cinza = rgb2gray(imgCorrigida);
bwSolida = imfill(cinza > 150, 'holes');
props = regionprops(bwSolida, 'Centroid', 'Orientation', 'Area', 'MajorAxisLength', 'MinorAxisLength');

% Filtrar apenas peças com tamanho e formato de dominó (razão comprimento/largura ~ 2)
validos = false(size(props));
for k = 1:numel(props)
    ratio = props(k).MajorAxisLength / max(props(k).MinorAxisLength, 1);
    if props(k).Area > 200 && props(k).Area < 3000 && ratio > 1.4 && ratio < 2.6
        validos(k) = true;
    end
end
props = props(validos);

if isempty(props)
    error('Nenhum dominó detetado na imagem!');
end

% 3. Converter centroide (u, v) do 1º dominó para coordenadas (X, Y) do robô
u = props(1).Centroid(1);
v = props(1).Centroid(2);
angulo_img = props(1).Orientation; % Ângulo em graus [-90, 90] no eixo horizontal da imagem
[X_alvo, Y_alvo] = transformPointsForward(tform, u, v);

% Mostrar resultado visual na imagem
figure; imshow(imgCorrigida); hold on;
plot(u, v, 'g+', 'MarkerSize', 15, 'LineWidth', 2);
title(sprintf('Alvo -> X: %.1f mm | Y: %.1f mm | Ângulo Img: %.1f°', X_alvo, Y_alvo, angulo_img));

fprintf('Dominó #1 -> Robô: X = %.2f mm, Y = %.2f mm, Ângulo imagem = %.1f°\n', X_alvo, Y_alvo, angulo_img);