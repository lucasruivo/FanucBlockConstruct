%% detetar_dominos.m
% Deteta dominós (60x30x30 mm, valores 1 a 5) sobre fundo preto mate,
% devolvendo números, centros (mm) e ângulo no referencial do mundo/robô.

clear; clc; close all;

%% 1. Configuração e Calibração
dadosCalib   = load('homografia_mesa.mat'); 
cameraParams = dadosCalib.cameraParams;  % Objeto cameraParameters
tform        = dadosCalib.tform;         % Objeto projtform2d (Píxeis -> Mundo Robô em mm)

% Dimensões reais das peças (mm)
compDominoMM   = 60.0;   % Comprimento nominal (mm)
largDominoMM   = 30.0;   % Largura nominal (mm)
tolDominoMM    = 12.0;   % Tolerância (+/- mm) para aceitar o retângulo
minDiamPintaMM = 4.0;    % Diâmetro mínimo real de uma pinta (mm)
maxDiamPintaMM = 11.0;   % Diâmetro máximo real de uma pinta (mm)
minCircPinta   = 0.55;   % Circularidade mínima (tolera pequenos reflexos/riscos)
mostrarDebug   = true;   % Mostra na consola o motivo de rejeição de candidatos

%% 2. Aquisição e Correção de Distorção da Lente
if ispc
    vid = videoinput('winvideo', 1, 'YUY2_640x480');
    set(vid, 'ReturnedColorspace', 'rgb');
    imgRaw = getsnapshot(vid);
    delete(vid);
else
    cam = webcam(2);
    imgRaw = snapshot(cam);
    clear cam;
end

img = undistortImage(imgRaw, cameraParams);

%% 3. Segmentação dos Retângulos Brancos (Fundo Preto Mate)
gray = rgb2gray(img);

% Limiar global (Otsu) separa o topo branco dos dominós do fundo preto
bwBranco = imbinarize(gray);

% Raio 1 (kernel 3x3): separa peças quase encostadas sem alargar demasiado as pintas a 640x480
bwBranco = imopen(bwBranco, strel('disk', 1));

% Tapar os buracos (pintas) para obter a silhueta sólida de cada dominó
bwSolido = imfill(bwBranco, 'holes');
bwSolido = bwareaopen(bwSolido, 400);

[L, numCandidatos] = bwlabel(bwSolido);
statsDom = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');

%% 4. Filtragem Geométrica em Milímetros e Contagem de Pintas
dominos = struct('id', {}, 'num1', {}, 'num2', {}, ...
                 'centro_mm', {}, 'centro1_mm', {}, 'centro2_mm', {}, ...
                 'angulo_mm', {}, 'centro_px', {}, 'centro1_px', {}, 'centro2_px', {});

% Fator exato para converter eixos da elipse equivalente em lados de um retângulo (sqrt(3)/2)
fatorRetangulo = sqrt(3) / 2;

kValid = 0;
for k = 1:numCandidatos
    c   = statsDom(k).Centroid;
    ori = statsDom(k).Orientation;
    a   = (statsDom(k).MajorAxisLength / 2) * fatorRetangulo; % Semi-comprimento real (px)
    b   = (statsDom(k).MinorAxisLength / 2) * fatorRetangulo; % Semi-largura real (px)
    
    eixoLongo = [cosd(ori), -sind(ori)];
    eixoCurto = [sind(ori),  cosd(ori)];
    
    % Medir comprimento e largura reais (mm) da mancha branca usando a homografia
    pL1_mm = px2mm(c - a * eixoLongo, tform);
    pL2_mm = px2mm(c + a * eixoLongo, tform);
    compMM = hypot(pL2_mm(1) - pL1_mm(1), pL2_mm(2) - pL1_mm(2));
    
    pC1_mm = px2mm(c - b * eixoCurto, tform);
    pC2_mm = px2mm(c + b * eixoCurto, tform);
    largMM = hypot(pC2_mm(1) - pC1_mm(1), pC2_mm(2) - pC1_mm(2));
    
    % Verificar se corresponde a um dominó de 60 x 30 mm
    if abs(compMM - compDominoMM) > tolDominoMM || abs(largMM - largDominoMM) > tolDominoMM
        if mostrarDebug
            fprintf('Candidato %d rejeitado por tamanho: %.1f x %.1f mm\n', k, compMM, largMM);
        end
        continue;
    end
    
    % Isolar apenas as pintas pretas dentro deste dominó
    mascaraDom = (L == k);
    pintasDom  = mascaraDom & ~bwBranco;
    
    % Raio 1 fecha pequenos riscos sem colar pintas vizinhas
    pintasDom = imclose(pintasDom, strel('disk', 1));
    pintasDom = imfill(pintasDom, 'holes');
    
    statsPintas = regionprops(pintasDom, 'Centroid', 'EquivDiameter', 'Circularity');
    if isempty(statsPintas)
        continue;
    end
    
    % Validar cada pinta pelo seu diâmetro real (mm) e circularidade
    ptsPintasPx = [];
    for p = 1:numel(statsPintas)
        cp = statsPintas(p).Centroid;
        rp = statsPintas(p).EquivDiameter / 2;
        
        cp_mm    = px2mm(cp, tform);
        pEdge_mm = px2mm(cp + [rp, 0], tform);
        diamMM   = 2 * hypot(pEdge_mm(1) - cp_mm(1), pEdge_mm(2) - cp_mm(2));
        
        if diamMM >= minDiamPintaMM && diamMM <= maxDiamPintaMM && ...
           statsPintas(p).Circularity >= minCircPinta
            ptsPintasPx(end+1, :) = cp; %#ok<SAGROW>
        end
    end
    
    if size(ptsPintasPx, 1) < 2
        if mostrarDebug
            fprintf('Candidato %d (%.1fx%.1f mm) rejeitado: apenas %d pinta(s) válida(s).\n', ...
                    k, compMM, largMM, size(ptsPintasPx, 1));
        end
        continue;
    end
    
    % Dividir as pintas pelas duas metades do dominó
    proj = (ptsPintasPx - c) * eixoLongo';
    num1 = sum(proj < 0);   % Metade no sentido -eixoLongo
    num2 = sum(proj >= 0);  % Metade no sentido +eixoLongo
    
    % Sanity check para o conjunto de 1 a 5
    if num1 < 1 || num1 > 5 || num2 < 1 || num2 > 5
        warning('Candidato %d ignorado: leitura inválida [%d|%d].', k, num1, num2);
        continue;
    end
    
    % Centros geométricos de cada metade (a +/- 15 mm do centro total)
    c1_px = c - (0.5 * a) * eixoLongo;
    c2_px = c + (0.5 * a) * eixoLongo;
    
    % Converter todos os centros para milímetros reais do robô
    centro_mm = px2mm(c,     tform);
    c1_mm     = px2mm(c1_px, tform);
    c2_mm     = px2mm(c2_px, tform);
    
    % Ângulo direcionado no referencial real do robô (mm) de num1 (c1) para num2 (c2)
    angulo_mm = atan2d(c2_mm(2) - c1_mm(2), c2_mm(1) - c1_mm(1));
    
    % Guardar resultados
    kValid = kValid + 1;
    dominos(kValid).id         = kValid;
    dominos(kValid).num1       = num1;
    dominos(kValid).num2       = num2;
    dominos(kValid).centro_mm  = centro_mm;
    dominos(kValid).centro1_mm = c1_mm;
    dominos(kValid).centro2_mm = c2_mm;
    dominos(kValid).angulo_mm  = angulo_mm;
    dominos(kValid).centro_px  = c;
    dominos(kValid).centro1_px = c1_px;
    dominos(kValid).centro2_px = c2_px;
end

%% 5. Visualização na Imagem
figure; imshow(img); hold on;
title(sprintf('Dominós válidos detetados: %d', numel(dominos)), 'FontSize', 14);
cores = lines(max(1, numel(dominos)));

for i = 1:numel(dominos)
    d = dominos(i);
    cor = cores(i, :);
    
    plot([d.centro1_px(1) d.centro2_px(1)], [d.centro1_px(2) d.centro2_px(2)], ...
         '-', 'Color', cor, 'LineWidth', 2);
    plot(d.centro_px(1), d.centro_px(2), 'yx', 'MarkerSize', 14, 'LineWidth', 3);
    
    text(d.centro1_px(1), d.centro1_px(2), num2str(d.num1), 'Color', 'w', ...
         'FontWeight', 'bold', 'FontSize', 12, 'BackgroundColor', 'r', 'HorizontalAlignment', 'center');
    text(d.centro2_px(1), d.centro2_px(2), num2str(d.num2), 'Color', 'w', ...
         'FontWeight', 'bold', 'FontSize', 12, 'BackgroundColor', 'b', 'HorizontalAlignment', 'center');
    
    etiqueta = sprintf('#%d [%d|%d] | (%.1f, %.1f)mm | %.0f°', ...
                       d.id, d.num1, d.num2, d.centro_mm(1), d.centro_mm(2), d.angulo_mm);
    text(d.centro_px(1), d.centro_px(2) - 38, etiqueta, ...
         'Color', 'y', 'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
end
hold off;

%% 6. Tabela Final para o Controlo do Braço Robótico
if ~isempty(dominos)
    tabelaRobo = table([dominos.id]', [dominos.num1]', [dominos.num2]', ...
                       vertcat(dominos.centro_mm), [dominos.angulo_mm]', ...
                       'VariableNames', {'ID', 'Num1', 'Num2', 'Centro_XY_mm', 'Angulo_Mundo_deg'});
    disp(tabelaRobo);
else
    disp('Nenhum dominó válido encontrado. Verifica a iluminação ou a calibração.');
end

%% Função Auxiliar: Píxeis -> Milímetros no Referencial WORLD do Robô
function ptsMM = px2mm(ptsPx, tform)
    ptsMM = transformPointsForward(tform, ptsPx);
end