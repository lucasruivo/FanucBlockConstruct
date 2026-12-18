clear; clc;
load('calib_camara.mat', 'cameraParams');
load('temp_cantos_xadrez.mat', 'ptsImagem');

% 1. SUBSTITUI PELOS VALORES [X, Y] LIDOS NO TEACH PENDANT (P1 a P4)
ptsRobo = [
    703.817, -43.472;   % P1
    703.819,  -185.001;   % P2
    849.735,   -40.780;   % P3
    852.039,   -183.612    % P4
    ];

% 2. SUBSTITUI PELA ALTURA E ORIENTAÇÃO LIDAS NO TEACH PENDANT
Z_topo_domino = 109.444; % Z ao tocar no topo do tabuleiro/dominó
W_vertical    = 179.222; % W da garra na vertical
P_vertical    = -0.396;  % P da garra na vertical
R_base        = -88.973; % R base da garra

Z_seguranca = Z_topo_domino + 60; % Altura segura de deslocação (mm)
Z_agarre    = Z_topo_domino - 15;  % Altura para fechar os dedos no dominó (mm)

% 3. Calcular a transformação projetiva (Píxeis -> Milímetros)
tform = fitgeotform2d(ptsImagem, ptsRobo, 'projective');

% 4. Validar precisão reprojetando os 4 cantos
ptsCheck = transformPointsForward(tform, ptsImagem);
erros_mm = sqrt(sum((ptsCheck - ptsRobo).^2, 2));
fprintf('Erro médio da calibração plano-a-plano: %.2f mm\n', mean(erros_mm));

save('homografia_mesa.mat', 'tform', 'cameraParams', ...
    'Z_topo_domino', 'Z_seguranca', 'Z_agarre', ...
    'W_vertical', 'P_vertical', 'R_base');
disp('Ficheiro "homografia_mesa.mat" guardado com sucesso!');