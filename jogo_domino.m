function jogo_domino()
% JOGO_DOMINO Jogo de dominó interativo entre utilizador e robô Fanuc.
%   Integra a visão computacional (codigo_view.m / test_grab.m),
%   a calibração da câmara e mesa (calib_camara.mat / homografia_mesa.mat)
%   e o controlo do manipulador Fanuc através da pasta fanuctoolbox/.
%
%   Divisão horizontal (eixo X da imagem):
%     - Metade Esquerda: Banco de peças disponíveis
%     - Metade Direita:  Zona da montagem (tabuleiro)

    clc;
    close all;

    pastaRepo = fileparts(mfilename('fullpath'));
    addpath(fullfile(pastaRepo, 'fanuctoolbox'));

    %% 1. Carregar calibrações existentes no repositório
    [cameraParams, tform, dadosMesa] = carregarCalibracoes(pastaRepo);
    cfg = criarConfiguracao(dadosMesa);

    %% 2. Ligar ao Fanuc e executar movimento inicial obrigatório
    robCOMM = [];
    cleanupObj = []; %#ok<NASGU>
    recolha = struct('usarJuntas', false, ...
                     'joints', zeros(1, 6), ...
                     'cart', [cfg.posRecolhaCart, cfg.wVertical, cfg.pVertical, cfg.rBase]);

    if ~cfg.modoSimulacao
        fprintf('A ligar ao controlador Fanuc (%s:%d)...\n', cfg.robotIP, cfg.robotPort);
        robCOMM = Comm_Open(cfg.robotPort, cfg.robotIP);
        cleanupObj = onCleanup(@() fecharComSeguranca(robCOMM));

        jInit = Get_Joints(robCOMM);
        posInit = Get_Cart_Abs(robCOMM);
        if isempty(jInit) || numel(jInit) ~= 6 || isempty(posInit) || size(posInit, 1) < 2
            error('jogo_domino:FalhaLeituraRobo', ...
                  'Não foi possível ler as juntas ou posição cartesiana do Fanuc.');
        end

        % Obrigatório no RobCOMM: executar primeiro um movimento em Juntas
        Mov_Joints(robCOMM, jInit(1), jInit(2), jInit(3), jInit(4), jInit(5), jInit(6), ...
                   0, cfg.velJuntas, 1);
        WaitForFanucToStop(robCOMM);

        % Garantir que a garra começa fora do campo de visão da câmara
        recolha = configurarPosicaoRecolha(robCOMM, jInit, posInit, tform, cameraParams, cfg);
        recolherForaCamara(robCOMM, recolha, cfg);
    else
        fprintf('[MODO SIMULAÇÃO] Execução sem ligação física ao Fanuc.\n');
    end

    %% 3. Ciclo principal de turnos
    fprintf('\n======================================================\n');
    fprintf('               JOGO DE DOMINÓ - FANUC                 \n');
    fprintf('  Lado Esquerdo: Peças disponíveis                    \n');
    fprintf('  Lado Direito:  Zona da montagem                     \n');
    fprintf('======================================================\n\n');

    hFig = figure('Name', 'Jogo de Dominó - Visão Fanuc', 'NumberTitle', 'off');

    while true
        cmd = input('Faz a tua jogada e pressiona [ENTER] para a vez do robô (ou "q" para terminar): ', 's');
        if strcmpi(strtrim(cmd), 'q')
            fprintf('Jogo terminado pelo utilizador.\n');
            break;
        end

        % 3.1 Captura de imagem calibrada e divisão horizontal (X)
        img = capturarImagemCalibrada(cameraParams, cfg);
        [altImg, largImg, ~] = size(img);
        meioX = floor(largImg / 2);

        imgEsquerda = img(:, 1:meioX, :);
        imgDireita  = img(:, meioX+1:end, :);

        % 3.2 Visão computacional nas duas metades
        [pecasDisponiveis, dominosEsquerda] = detetarPecasEsquerda(imgEsquerda, 0, tform, cfg);
        [extremidades, pontasInfo, dominosDireita] = detetarExtremidadesDireita(imgDireita, meioX, tform, cfg);

        fprintf('\n--- Estado Detetado ---\n');
        if isempty(pecasDisponiveis)
            fprintf('Lado Esquerdo: nenhuma peça válida detetada.\n');
        else
            fprintf('Lado Esquerdo (%d peça(s) disponíveis):\n', height(pecasDisponiveis));
            disp(pecasDisponiveis);
        end

        if isempty(extremidades)
            fprintf('Lado Direito: montagem vazia [].\n');
        else
            fprintf('Lado Direito (%d peça(s)): extremidades livres = [%d, %d].\n', ...
                    numel(dominosDireita), extremidades(1), extremidades(2));
        end

        if isempty(pecasDisponiveis)
            atualizarVisualizacao(hFig, img, meioX, dominosEsquerda, dominosDireita, ...
                                  extremidades, [], cfg);
            fprintf('[AVISO] Sem peças disponíveis do lado esquerdo. Faz uma ação ou prime "q" para sair.\n\n');
            continue;
        end

        % 3.3 Decisão e planeamento de encaixe do robô
        [jogada, temPecaCompativel, existePecaNoValor] = escolherEPlanearJogada( ...
            pecasDisponiveis, extremidades, pontasInfo, dominosDireita, ...
            [altImg, largImg], meioX, tform, robCOMM, cfg);

        atualizarVisualizacao(hFig, img, meioX, dominosEsquerda, dominosDireita, ...
                              extremidades, jogada, cfg);

        if ~temPecaCompativel
            if ~existePecaNoValor
                fprintf('[ROBÔ] Nenhuma peça compatível com [%d, %d]. Passo a vez! Pressiona [ENTER] para continuar.\n\n', ...
                        extremidades(1), extremidades(2));
            else
                fprintf('[ROBÔ] Existem peças com o número certo, mas sem espaço/alcance válido na montagem. Passo a vez!\n\n');
            end
            continue;
        end

        fprintf('[ROBÔ] Peça escolhida: [%d | %d] (ID %d)\n', ...
                jogada.peca.ValorA, jogada.peca.ValorB, jogada.peca.ID);
        fprintf('       Pick  (Esq): Px=(%.1f, %.1f) -> Mesa=(%.1f, %.1f) mm | Ang=%.1f° | R=%.1f°\n', ...
                jogada.peca.X_px, jogada.peca.Y_px, jogada.X_pick, jogada.Y_pick, jogada.peca.Angulo, jogada.R_pick);
        if isempty(extremidades)
            fprintf('       Place (Dir): Primeira peça no centro da montagem -> Mesa=(%.1f, %.1f) mm | Ang=%.1f° | R=%.1f°\n', ...
                    jogada.X_place, jogada.Y_place, jogada.anguloPlace, jogada.R_place);
        else
            fprintf('       Place (Dir): Encaixe na ponta %d -> Mesa=(%.1f, %.1f) mm | Ang=%.1f° | R=%.1f°\n', ...
                    jogada.pontaAlvo, jogada.X_place, jogada.Y_place, jogada.anguloPlace, jogada.R_place);
        end

        % 3.4 Execução física Pick & Place com fanuctoolbox
        if ~cfg.modoSimulacao
            executarPickAndPlaceFanuc(robCOMM, jogada, recolha, cfg);
        else
            fprintf('[MODO SIMULAÇÃO] Pick & Place simulado com sucesso.\n');
        end
        fprintf('------------------------------------------------------\n\n');
    end
end

%% ==================== CONFIGURAÇÃO E CALIBRAÇÃO ====================

function [cameraParams, tform, dadosMesa] = carregarCalibracoes(pastaRepo)
% Carrega calib_camara.mat e homografia_mesa.mat preservando os nomes exatos do repositório.
    caminhoCam = fullfile(pastaRepo, 'calib_camara.mat');
    caminhoMesa = fullfile(pastaRepo, 'homografia_mesa.mat');

    if ~isfile(caminhoCam)
        error('jogo_domino:FicheiroEmFalta', 'Ficheiro não encontrado: %s', caminhoCam);
    end
    if ~isfile(caminhoMesa)
        error('jogo_domino:FicheiroEmFalta', 'Ficheiro não encontrado: %s', caminhoMesa);
    end

    dadosCam = load(caminhoCam);
    dadosMesa = load(caminhoMesa);

    if isfield(dadosCam, 'cameraParams')
        cameraParams = dadosCam.cameraParams;
    elseif isfield(dadosMesa, 'cameraParams')
        cameraParams = dadosMesa.cameraParams;
    else
        error('jogo_domino:VariavelEmFalta', 'Variável cameraParams não encontrada em calib_camara.mat.');
    end

    if ~isfield(dadosMesa, 'tform')
        error('jogo_domino:VariavelEmFalta', 'Variável tform não encontrada em homografia_mesa.mat.');
    end
    tform = dadosMesa.tform;
end

function cfg = criarConfiguracao(dadosMesa)
% Constrói a struct de configuração com os parâmetros calibrados da mesa e da visão.
    cfg = struct();

    % Controlo e ligação ao robô Fanuc
    cfg.modoSimulacao = false;          % Mudar para true para testar apenas visão/decisão sem robô
    cfg.robotIP       = '192.168.0.230';
    cfg.robotPort     = 4900;
    cfg.camIndex      = 2;              % Igual a codigo_view.m / test_grab.m (webcam(2))

    % Alturas e orientação da garra (valores de homografia_mesa.mat)
    cfg.zTopoDomino   = obterCampoOuDefault(dadosMesa, 'Z_topo_domino', 109.444);
    cfg.zSeguro       = obterCampoOuDefault(dadosMesa, 'Z_seguranca',   169.444);
    cfg.zPegar        = obterCampoOuDefault(dadosMesa, 'Z_agarre',       94.444);
    cfg.offsetZPousarMM = 1.5;          % Pequena folga para pousar sem esmagar na mesa
    cfg.zPousar       = cfg.zPegar + cfg.offsetZPousarMM;
    cfg.wVertical     = obterCampoOuDefault(dadosMesa, 'W_vertical',    179.222);
    cfg.pVertical     = obterCampoOuDefault(dadosMesa, 'P_vertical',     -0.396);
    cfg.rBase         = obterCampoOuDefault(dadosMesa, 'R_base',        -88.973);

    % Ajuste opcional caso os dedos da garra fechem a 90° face ao eixo longo da peça
    cfg.offsetAnguloGarraDeg = 0.0;

    % Velocidades e temporizações (fanuctoolbox)
    cfg.velJuntas       = 200;
    cfg.velViagem       = 200;
    cfg.velAproximacao  = 80;
    cfg.tempoGarra      = 0.5;
    cfg.posRecolhaCart  = [400.0, 0.0, max(cfg.zSeguro + 60.0, 245.0)];

    % Parâmetros geométricos dos dominós e visão (codigo_view.m)
    cfg.compDominoMM     = 60.0;
    cfg.largDominoMM     = 30.0;
    cfg.tolDominoMM      = 12.0;
    cfg.minDiamPintaMM   = 4.0;
    cfg.maxDiamPintaMM   = 11.0;
    cfg.minCircPinta     = 0.55;
    cfg.minValorPeca     = 1;
    cfg.maxValorPeca     = 5;
    cfg.areaMinBlobPx    = 400;
    cfg.folgaEncaixeMM   = 4.0;         % Folga física/visual entre peças na montagem
    cfg.limiarLigacaoMM  = 52.0;        % Distância máxima entre meias-peças encostadas
    cfg.margemBordaPx    = 55;          % Margem de segurança dentro da metade direita
    cfg.mostrarDebugVisao = false;
end

function val = obterCampoOuDefault(s, nomeCampo, defaultVal)
    if isfield(s, nomeCampo) && ~isempty(s.(nomeCampo))
        val = double(s.(nomeCampo));
    else
        val = defaultVal;
    end
end

%% ==================== AQUISIÇÃO E VISÃO COMPUTACIONAL ====================

function img = capturarImagemCalibrada(cameraParams, cfg)
% Captura um frame da câmara e corrige a distorção da lente com calib_camara.mat.
    if ispc
        vid = videoinput('winvideo', 1, 'YUY2_640x480');
        set(vid, 'ReturnedColorspace', 'rgb');
        imgRaw = getsnapshot(vid);
        delete(vid);
    else
        cam = webcam(cfg.camIndex);
        % Descartar primeiros frames para estabilizar exposição automática se ativa
        for k = 1:3
            imgRaw = snapshot(cam); %#ok<NASGU>
        end
        imgRaw = snapshot(cam);
        clear cam;
    end

    img = undistortImage(imgRaw, cameraParams);
end

function [tabelaPecas, dominos] = detetarPecasEsquerda(imgEsquerda, offsetX, tform, cfg)
% Deteta todas as peças disponíveis no lado esquerdo e devolve a tabela requerida:
%   ID, ValorA, ValorB, X_px, Y_px, Angulo
    dominos = detetarDominosZona(imgEsquerda, offsetX, tform, cfg);

    if isempty(dominos)
        tabelaPecas = table([], [], [], [], [], [], ...
            'VariableNames', {'ID', 'ValorA', 'ValorB', 'X_px', 'Y_px', 'Angulo'});
        return;
    end

    centrosPx = vertcat(dominos.centro_px);
    tabelaPecas = table( ...
        [dominos.id]', ...
        [dominos.num1]', ...
        [dominos.num2]', ...
        centrosPx(:, 1), ...
        centrosPx(:, 2), ...
        [dominos.angulo_mm]', ...
        'VariableNames', {'ID', 'ValorA', 'ValorB', 'X_px', 'Y_px', 'Angulo'});
end

function dominos = detetarDominosZona(imgZona, offsetX, tform, cfg)
% Aplica a pipeline do codigo_view.m numa zona (esquerda ou direita),
% somando offsetX às coordenadas locais em píxeis antes da homografia.
    dominos = struct('id', {}, 'num1', {}, 'num2', {}, ...
                     'centro_mm', {}, 'centro1_mm', {}, 'centro2_mm', {}, ...
                     'angulo_mm', {}, 'centro_px', {}, 'centro1_px', {}, 'centro2_px', {});

    if isempty(imgZona)
        return;
    end

    gray = rgb2gray(imgZona);

    % Limiar global (Otsu) separa o topo branco dos dominós do fundo preto
    bwBranco = imbinarize(gray);
    bwBranco = imopen(bwBranco, strel('disk', 1));

    % Silhueta sólida de cada dominó
    bwSolido = imfill(bwBranco, 'holes');
    bwSolido = bwareaopen(bwSolido, cfg.areaMinBlobPx);

    % Separar peças eventualmente encostadas antes do regionprops
    bwSolido = separarBlobsEncostados(bwSolido, offsetX, tform, cfg);

    [L, numCandidatos] = bwlabel(bwSolido);
    statsDom = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');

    fatorRetangulo = sqrt(3) / 2;
    kValid = 0;

    for k = 1:numCandidatos
        cLocal = statsDom(k).Centroid;
        cFull  = cLocal + [offsetX, 0];
        ori    = statsDom(k).Orientation;
        a      = (statsDom(k).MajorAxisLength / 2) * fatorRetangulo;
        b      = (statsDom(k).MinorAxisLength / 2) * fatorRetangulo;

        eixoLongo = [cosd(ori), -sind(ori)];
        eixoCurto = [sind(ori),  cosd(ori)];

        % Comprimento e largura reais (mm) usando a homografia global
        [pL1_x, pL1_y] = pixelParaMesa(cFull(1) - a * eixoLongo(1), cFull(2) - a * eixoLongo(2), tform);
        [pL2_x, pL2_y] = pixelParaMesa(cFull(1) + a * eixoLongo(1), cFull(2) + a * eixoLongo(2), tform);
        compMM = hypot(pL2_x - pL1_x, pL2_y - pL1_y);

        [pC1_x, pC1_y] = pixelParaMesa(cFull(1) - b * eixoCurto(1), cFull(2) - b * eixoCurto(2), tform);
        [pC2_x, pC2_y] = pixelParaMesa(cFull(1) + b * eixoCurto(1), cFull(2) + b * eixoCurto(2), tform);
        largMM = hypot(pC2_x - pC1_x, pC2_y - pC1_y);

        if abs(compMM - cfg.compDominoMM) > cfg.tolDominoMM || ...
           abs(largMM - cfg.largDominoMM) > cfg.tolDominoMM
            if cfg.mostrarDebugVisao
                fprintf('[Visão] Candidato %d rejeitado (%.1f x %.1f mm)\n', k, compMM, largMM);
            end
            continue;
        end

        % Isolar pintas pretas dentro do dominó
        mascaraDom = (L == k);
        pintasDom  = mascaraDom & ~bwBranco;
        pintasDom  = imclose(pintasDom, strel('disk', 1));
        pintasDom  = imfill(pintasDom, 'holes');

        statsPintas = regionprops(pintasDom, 'Centroid', 'EquivDiameter', 'Circularity');
        if isempty(statsPintas)
            continue;
        end

        ptsPintasPx = [];
        for p = 1:numel(statsPintas)
            cpFull = statsPintas(p).Centroid + [offsetX, 0];
            rp = statsPintas(p).EquivDiameter / 2;

            [cp_x, cp_y]       = pixelParaMesa(cpFull(1), cpFull(2), tform);
            [edge_x, edge_y]   = pixelParaMesa(cpFull(1) + rp, cpFull(2), tform);
            diamMM = 2 * hypot(edge_x - cp_x, edge_y - cp_y);

            if diamMM >= cfg.minDiamPintaMM && diamMM <= cfg.maxDiamPintaMM && ...
               statsPintas(p).Circularity >= cfg.minCircPinta
                ptsPintasPx(end+1, :) = cpFull; %#ok<AGROW>
            end
        end

        if size(ptsPintasPx, 1) < 2
            continue;
        end

        proj = (ptsPintasPx - cFull) * eixoLongo';
        num1 = sum(proj < 0);
        num2 = sum(proj >= 0);

        if num1 < cfg.minValorPeca || num1 > cfg.maxValorPeca || ...
           num2 < cfg.minValorPeca || num2 > cfg.maxValorPeca
            if cfg.mostrarDebugVisao
                fprintf('[Visão] Candidato %d leitura fora de [%d..%d]: [%d|%d]\n', ...
                        k, cfg.minValorPeca, cfg.maxValorPeca, num1, num2);
            end
            continue;
        end

        c1_px = cFull - (0.5 * a) * eixoLongo;
        c2_px = cFull + (0.5 * a) * eixoLongo;

        [cx_mm, cy_mm]   = pixelParaMesa(cFull(1), cFull(2), tform);
        [c1x_mm, c1y_mm] = pixelParaMesa(c1_px(1), c1_px(2), tform);
        [c2x_mm, c2y_mm] = pixelParaMesa(c2_px(1), c2_px(2), tform);

        angulo_mm = atan2d(c2y_mm - c1y_mm, c2x_mm - c1x_mm);

        kValid = kValid + 1;
        dominos(kValid).id         = kValid;
        dominos(kValid).num1       = num1;
        dominos(kValid).num2       = num2;
        dominos(kValid).centro_mm  = [cx_mm, cy_mm];
        dominos(kValid).centro1_mm = [c1x_mm, c1y_mm];
        dominos(kValid).centro2_mm = [c2x_mm, c2y_mm];
        dominos(kValid).angulo_mm  = angulo_mm;
        dominos(kValid).centro_px  = cFull;
        dominos(kValid).centro1_px = c1_px;
        dominos(kValid).centro2_px = c2_px;
    end
end

function bwSeparado = separarBlobsEncostados(bwSolido, offsetX, tform, cfg)
% Se um componente ligado for maior do que um único dominó (60x30 mm), tenta
% separá-lo por abertura morfológica ou corte perpendicular no ponto médio.
    bwSeparado = bwSolido;
    [L, n] = bwlabel(bwSolido);
    if n == 0
        return;
    end

    stats = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');
    fatorRetangulo = sqrt(3) / 2;

    for k = 1:n
        cFull = stats(k).Centroid + [offsetX, 0];
        ori   = stats(k).Orientation;
        a     = (stats(k).MajorAxisLength / 2) * fatorRetangulo;
        b     = (stats(k).MinorAxisLength / 2) * fatorRetangulo;

        eixoLongo = [cosd(ori), -sind(ori)];
        eixoCurto = [sind(ori),  cosd(ori)];

        [pL1_x, pL1_y] = pixelParaMesa(cFull(1) - a * eixoLongo(1), cFull(2) - a * eixoLongo(2), tform);
        [pL2_x, pL2_y] = pixelParaMesa(cFull(1) + a * eixoLongo(1), cFull(2) + a * eixoLongo(2), tform);
        compMM = hypot(pL2_x - pL1_x, pL2_y - pL1_y);

        [pC1_x, pC1_y] = pixelParaMesa(cFull(1) - b * eixoCurto(1), cFull(2) - b * eixoCurto(2), tform);
        [pC2_x, pC2_y] = pixelParaMesa(cFull(1) + b * eixoCurto(1), cFull(2) + b * eixoCurto(2), tform);
        largMM = hypot(pC2_x - pC1_x, pC2_y - pC1_y);

        if compMM <= cfg.compDominoMM + cfg.tolDominoMM && ...
           largMM <= cfg.largDominoMM + cfg.tolDominoMM
            continue;
        end

        blobMask = (L == k);
        separou = false;

        % Tentar abertura morfológica ligeira apenas neste blob sobredimensionado
        for r = [3, 5]
            cand = imopen(blobMask, strel('disk', r));
            cand = bwareaopen(cand, cfg.areaMinBlobPx);
            [~, nSub] = bwlabel(cand);
            if nSub >= 2
                bwSeparado(blobMask) = false;
                bwSeparado = bwSeparado | cand;
                separou = true;
                break;
            end
        end

        % Caso especial: 2 dominós colineares perfeitamente encostados (~120x30 mm)
        if ~separou && abs(compMM - 2 * cfg.compDominoMM) <= 2 * cfg.tolDominoMM && ...
           abs(largMM - cfg.largDominoMM) <= cfg.tolDominoMM
            [ys, xs] = find(blobMask);
            cLocal = stats(k).Centroid;
            proj = (xs - cLocal(1)) * eixoLongo(1) + (ys - cLocal(2)) * eixoLongo(2);
            corte = abs(proj) <= 1.5;
            idxCorte = sub2ind(size(bwSeparado), ys(corte), xs(corte));
            bwSeparado(idxCorte) = false;
        end
    end
end

%% ==================== RECONSTRUÇÃO DA MONTAGEM (LADO DIREITO) ====================

function [extremidades, pontasInfo, dominosDireita] = detetarExtremidadesDireita(imgDireita, offsetX, tform, cfg)
% Analisa a montagem atual no lado direito e devolve:
%   - extremidades: [ponta1, ponta2] ou [] se não houver peças
%   - pontasInfo:   struct array (2 elementos) com valor, centro_meia_mm,
%                   dir_saida_mm, centro_meia_px e flag isDuplaTransversal.
    dominosDireita = detetarDominosZona(imgDireita, offsetX, tform, cfg);
    n = numel(dominosDireita);

    if n == 0
        extremidades = [];
        pontasInfo = struct([]);
        return;
    end

    if n == 1
        d = dominosDireita(1);
        u12 = normalizarVetor(d.centro2_mm - d.centro1_mm);
        pontasInfo = [ ...
            criarPontaStruct(1, d.num1, d.centro1_mm, -u12, d.centro1_px, false), ...
            criarPontaStruct(1, d.num2, d.centro2_mm,  u12, d.centro2_px, false) ...
        ];
        extremidades = [d.num1, d.num2];
        return;
    end

    % Construir todas as ligações candidatas entre meias-peças de dominós distintos
    arestas = struct('i', {}, 'j', {}, 'a', {}, 'b', {}, 'dist', {});
    for i = 1:(n - 1)
        ci = {dominosDireita(i).centro1_mm, dominosDireita(i).centro2_mm};
        for j = (i + 1):n
            cj = {dominosDireita(j).centro1_mm, dominosDireita(j).centro2_mm};
            melhorDist = inf;
            melhorA = 1;
            melhorB = 1;
            for a = 1:2
                for b = 1:2
                    distAB = norm(ci{a} - cj{b});
                    if distAB < melhorDist
                        melhorDist = distAB;
                        melhorA = a;
                        melhorB = b;
                    end
                end
            end
            if melhorDist <= cfg.limiarLigacaoMM
                idx = numel(arestas) + 1;
                arestas(idx).i = i;
                arestas(idx).j = j;
                arestas(idx).a = melhorA;
                arestas(idx).b = melhorB;
                arestas(idx).dist = melhorDist;
            end
        end
    end

    % Ordenar por distância crescente e construir cadeia linear (árvore com grau <= 2)
    if ~isempty(arestas)
        [~, ordem] = sort([arestas.dist]);
        arestas = arestas(ordem);
    end

    compId = 1:n;
    metadeUsada = false(n, 2);
    grau = zeros(n, 1);
    vizinhoDe = zeros(n, 1);
    vizinhoMetade = zeros(n, 1);
    metadeLigada = zeros(n, 1);

    for k = 1:numel(arestas)
        e = arestas(k);
        if compId(e.i) == compId(e.j)
            continue; % Evitar ciclos
        end
        if metadeUsada(e.i, e.a) || metadeUsada(e.j, e.b)
            continue; % Cada meia-peça liga no máximo a outra
        end
        if grau(e.i) >= 2 || grau(e.j) >= 2
            continue; % Cadeia linear de dominó tem no máximo grau 2
        end

        % Aceitar ligação
        oldComp = compId(e.j);
        newComp = compId(e.i);
        compId(compId == oldComp) = newComp;

        metadeUsada(e.i, e.a) = true;
        metadeUsada(e.j, e.b) = true;
        grau(e.i) = grau(e.i) + 1;
        grau(e.j) = grau(e.j) + 1;

        vizinhoDe(e.i) = e.j;
        vizinhoMetade(e.i) = e.b;
        metadeLigada(e.i) = e.a;

        vizinhoDe(e.j) = e.i;
        vizinhoMetade(e.j) = e.a;
        metadeLigada(e.j) = e.b;
    end

    % Escolher a maior componente conexa (ignora eventuais peças soltas na mesa)
    compsUnicas = unique(compId);
    melhorComp = compsUnicas(1);
    melhorTam = 0;
    for c = compsUnicas
        tam = sum(compId == c);
        if tam > melhorTam
            melhorTam = tam;
            melhorComp = c;
        end
    end

    membros = find(compId == melhorComp);
    if numel(membros) == 1
        d = dominosDireita(membros(1));
        u12 = normalizarVetor(d.centro2_mm - d.centro1_mm);
        pontasInfo = [ ...
            criarPontaStruct(membros(1), d.num1, d.centro1_mm, -u12, d.centro1_px, false), ...
            criarPontaStruct(membros(1), d.num2, d.centro2_mm,  u12, d.centro2_px, false) ...
        ];
        extremidades = [d.num1, d.num2];
        return;
    end

    nosExtremos = membros(grau(membros) == 1);
    if numel(nosExtremos) ~= 2
        % Fallback defensivo: usar os dois nós mais distantes da componente
        maxD = -1;
        nosExtremos = [membros(1), membros(end)];
        for ii = 1:numel(membros)
            for jj = (ii + 1):numel(membros)
                distIJ = norm(dominosDireita(membros(ii)).centro_mm - dominosDireita(membros(jj)).centro_mm);
                if distIJ > maxD
                    maxD = distIJ;
                    nosExtremos = [membros(ii), membros(jj)];
                end
            end
        end
    end

    pontasInfo = repmat(criarPontaStruct(0, 0, [0, 0], [1, 0], [0, 0], false), 1, 2);
    for p = 1:2
        idxDom = nosExtremos(p);
        d = dominosDireita(idxDom);
        aUsed = metadeLigada(idxDom);
        if aUsed == 0
            aUsed = 1;
        end
        aFree = 3 - aUsed;

        [valFree, cFreeMM, cFreePx] = obterMetadeDomino(d, aFree);
        [~, cUsedMM, ~] = obterMetadeDomino(d, aUsed);

        % Verificar se a ponta é uma dupla colocada transversalmente (em T)
        isDuplaTrans = false;
        idxViz = vizinhoDe(idxDom);
        if idxViz > 0 && d.num1 == d.num2
            dViz = dominosDireita(idxViz);
            uDom = normalizarVetor(d.centro2_mm - d.centro1_mm);
            uViz = normalizarVetor(dViz.centro2_mm - dViz.centro1_mm);
            [~, vizHalfMM, ~] = obterMetadeDomino(dViz, vizinhoMetade(idxDom));
            difDist = abs(norm(d.centro1_mm - vizHalfMM) - norm(d.centro2_mm - vizHalfMM));
            if abs(dot(uDom, uViz)) < 0.4 && difDist < 8.0
                isDuplaTrans = true;
                dirSaida = normalizarVetor(d.centro_mm - vizHalfMM);
                pontasInfo(p) = criarPontaStruct(idxDom, valFree, d.centro_mm, dirSaida, d.centro_px, true);
            end
        end

        if ~isDuplaTrans
            dirSaida = normalizarVetor(cFreeMM - cUsedMM);
            pontasInfo(p) = criarPontaStruct(idxDom, valFree, cFreeMM, dirSaida, cFreePx, false);
        end
    end

    extremidades = [pontasInfo(1).valor, pontasInfo(2).valor];
end

function ponta = criarPontaStruct(domIdx, valor, centroMeiaMM, dirSaidaMM, centroMeiaPx, isDuplaTrans)
    ponta = struct( ...
        'domIdx', domIdx, ...
        'valor', valor, ...
        'centro_meia_mm', centroMeiaMM, ...
        'dir_saida_mm', dirSaidaMM, ...
        'centro_meia_px', centroMeiaPx, ...
        'isDuplaTransversal', isDuplaTrans);
end

function [val, cMM, cPx] = obterMetadeDomino(d, metadeIdx)
    if metadeIdx == 1
        val = d.num1;
        cMM = d.centro1_mm;
        cPx = d.centro1_px;
    else
        val = d.num2;
        cMM = d.centro2_mm;
        cPx = d.centro2_px;
    end
end

%% ==================== LÓGICA DE DECISÃO E PLANEAMENTO ====================

function [jogada, temPecaCompativel, existePecaNoValor] = escolherEPlanearJogada( ...
    tabelaPecas, extremidades, pontasInfo, dominosDireita, tamImg, meioX, tform, robCOMM, cfg)
% Escolhe a jogada do robô:
%   - Tabuleiro vazio []: escolhe peça aleatória (randi) e coloca no centro do lado direito.
%   - Tabuleiro não vazio: filtra peças compatíveis com ponta1 ou ponta2,
%     escolhe aleatoriamente entre as válidas e calcula pose (X, Y, R) de encaixe.

    jogada = [];
    temPecaCompativel = false;
    existePecaNoValor = false;

    altImg  = tamImg(1);
    largImg = tamImg(2);
    centroDirPx = [meioX + (largImg - meioX) / 2, altImg / 2];
    [centroDirX, centroDirY] = pixelParaMesa(centroDirPx(1), centroDirPx(2), tform);
    centroDirMM = [centroDirX, centroDirY];

    %% Caso 1: Montagem vazia -> escolher peça aleatória e colocar no lado direito
    if isempty(extremidades)
        existePecaNoValor = true;
        ordemPecas = randperm(height(tabelaPecas));
        vFracs = [0.50, 0.42, 0.58, 0.35, 0.65];

        for idx = ordemPecas
            peca = tabelaPecas(idx, :);
            [X_pick, Y_pick] = pixelParaMesa(peca.X_px, peca.Y_px, tform);

            for vf = vFracs
                alvoPx = [centroDirPx(1), vf * altImg];
                [X_place, Y_place] = pixelParaMesa(alvoPx(1), alvoPx(2), tform);
                anguloPlace = 0.0; % Alinhado com o eixo X do robô

                [R_pick, R_place] = calcularAngulosGarra(peca.Angulo, anguloPlace, cfg);

                if posicaoDentroZonaDireita([X_place, Y_place], anguloPlace, tamImg, meioX, tform, cfg) && ...
                   verificarAlcancePickPlace(robCOMM, X_pick, Y_pick, R_pick, X_place, Y_place, R_place, cfg)
                    jogada = construirJogadaStruct(peca, [], X_pick, Y_pick, R_pick, ...
                                                   X_place, Y_place, R_place, anguloPlace, ...
                                                   [1, 0], alvoPx, tform);
                    temPecaCompativel = true;
                    return;
                end
            end
        end
        return;
    end

    %% Caso 2: Já existem peças -> filtrar peças compatíveis com ponta1 ou ponta2
    p1 = extremidades(1);
    p2 = extremidades(2);

    encaixaP1 = (tabelaPecas.ValorA == p1) | (tabelaPecas.ValorB == p1);
    encaixaP2 = (tabelaPecas.ValorA == p2) | (tabelaPecas.ValorB == p2);
    validas = find(encaixaP1 | encaixaP2);

    if isempty(validas)
        return;
    end
    existePecaNoValor = true;

    % Gerar todos os pares (peça válida, ponta compatível) e baralhar aleatoriamente
    pares = [];
    for k = 1:numel(validas)
        idxPeca = validas(k);
        peca = tabelaPecas(idxPeca, :);
        for p = 1:numel(pontasInfo)
            valPonta = pontasInfo(p).valor;
            if peca.ValorA == valPonta || peca.ValorB == valPonta
                pares(end+1, :) = [idxPeca, p]; %#ok<AGROW>
            end
        end
    end

    if isempty(pares)
        return;
    end

    % Garantir seleção aleatória uniforme (equivalente a randi) com fallback se uma ponta estiver sem espaço
    ordemPares = randperm(size(pares, 1));

    for m = ordemPares
        idxPeca = pares(m, 1);
        idxPonta = pares(m, 2);
        peca = tabelaPecas(idxPeca, :);
        ponta = pontasInfo(idxPonta);

        [X_pick, Y_pick] = pixelParaMesa(peca.X_px, peca.Y_px, tform);

        % 3 direções candidatas de encaixe: em linha, curva 90° p/ o centro, curva 90° oposta
        dirBase = normalizarVetor(ponta.dir_saida_mm);
        perp1 = [-dirBase(2), dirBase(1)];
        perp2 = -perp1;

        pontoCurva1 = ponta.centro_meia_mm + 45 * perp1;
        pontoCurva2 = ponta.centro_meia_mm + 45 * perp2;
        if norm(pontoCurva1 - centroDirMM) <= norm(pontoCurva2 - centroDirMM)
            dirsCandidatas = [dirBase; perp1; perp2];
        else
            dirsCandidatas = [dirBase; perp2; perp1];
        end

        % Centro da metade que vai encostar à ponta livre (com folga de 4 mm)
        centroMeiaEncaixeMM = ponta.centro_meia_mm + ...
                              (cfg.largDominoMM + cfg.folgaEncaixeMM) * dirBase;

        for dIdx = 1:size(dirsCandidatas, 1)
            dirColoc = dirsCandidatas(dIdx, :);
            centroNovoMM = centroMeiaEncaixeMM + (cfg.compDominoMM / 4) * dirColoc;

            % Orientar o dominó para o lado certo (ValorA ou ValorB encostado à ponta)
            if peca.ValorA == ponta.valor && peca.ValorB ~= ponta.valor
                anguloPlace = atan2d(dirColoc(2), dirColoc(1));
            elseif peca.ValorB == ponta.valor && peca.ValorA ~= ponta.valor
                anguloPlace = atan2d(-dirColoc(2), -dirColoc(1));
            else
                % Dupla compatível: ambos os lados têm o mesmo valor
                anguloPlace = atan2d(dirColoc(2), dirColoc(1));
            end

            if ~posicaoDentroZonaDireita(centroNovoMM, anguloPlace, tamImg, meioX, tform, cfg)
                continue;
            end
            if haSobreposicao(centroNovoMM, dominosDireita, ponta.domIdx, cfg)
                continue;
            end

            [R_pick, R_place] = calcularAngulosGarra(peca.Angulo, anguloPlace, cfg);

            if ~verificarAlcancePickPlace(robCOMM, X_pick, Y_pick, R_pick, ...
                                          centroNovoMM(1), centroNovoMM(2), R_place, cfg)
                continue;
            end

            alvoPx = transformPointsInverse(tform, centroNovoMM);
            jogada = construirJogadaStruct(peca, ponta.valor, X_pick, Y_pick, R_pick, ...
                                           centroNovoMM(1), centroNovoMM(2), R_place, ...
                                           anguloPlace, dirColoc, alvoPx, tform);
            temPecaCompativel = true;
            return;
        end
    end
end

function jogada = construirJogadaStruct(peca, pontaAlvo, X_pick, Y_pick, R_pick, ...
                                        X_place, Y_place, R_place, anguloPlace, dirColoc, alvoPx, tform)
    eixo = [cosd(anguloPlace), sind(anguloPlace)];
    c1MM = [X_place, Y_place] - 15 * eixo;
    c2MM = [X_place, Y_place] + 15 * eixo;
    c1Px = transformPointsInverse(tform, c1MM);
    c2Px = transformPointsInverse(tform, c2MM);

    jogada = struct( ...
        'peca', peca, ...
        'pontaAlvo', pontaAlvo, ...
        'X_pick', X_pick, ...
        'Y_pick', Y_pick, ...
        'R_pick', R_pick, ...
        'X_place', X_place, ...
        'Y_place', Y_place, ...
        'R_place', R_place, ...
        'anguloPlace', anguloPlace, ...
        'dirColoc', dirColoc, ...
        'alvoPx', alvoPx, ...
        'c1Px', c1Px, ...
        'c2Px', c2Px);
end

function ok = posicaoDentroZonaDireita(centroMM, anguloDeg, tamImg, meioX, tform, cfg)
% Verifica se o dominó completo cabe dentro da metade direita da imagem com margem.
    altImg  = tamImg(1);
    largImg = tamImg(2);

    eixoL = [cosd(anguloDeg), sind(anguloDeg)];
    eixoC = [-eixoL(2), eixoL(1)];

    cantosMM = [
        centroMM + 30 * eixoL + 15 * eixoC;
        centroMM + 30 * eixoL - 15 * eixoC;
        centroMM - 30 * eixoL + 15 * eixoC;
        centroMM - 30 * eixoL - 15 * eixoC
    ];

    cantosPx = transformPointsInverse(tform, cantosMM);
    m = cfg.margemBordaPx;

    ok = all(cantosPx(:, 1) >= (meioX + m)) && ...
         all(cantosPx(:, 1) <= (largImg - m)) && ...
         all(cantosPx(:, 2) >= m) && ...
         all(cantosPx(:, 2) <= (altImg - m));
end

function colide = haSobreposicao(centroNovoMM, dominosDireita, idxPontaDom, cfg)
% Garante distância mínima segura entre a nova peça e as peças existentes na montagem.
    colide = false;
    if isempty(dominosDireita)
        return;
    end

    for k = 1:numel(dominosDireita)
        d = dominosDireita(k);
        if norm(centroNovoMM - d.centro_mm) < (cfg.compDominoMM - 10.0)
            colide = true;
            return;
        end
        if k ~= idxPontaDom
            if norm(centroNovoMM - d.centro1_mm) < 38.0 || ...
               norm(centroNovoMM - d.centro2_mm) < 38.0
                colide = true;
                return;
            end
        end
    end
end

function [R_pick, R_place] = calcularAngulosGarra(angPickMundo, angPlaceMundo, cfg)
% Escolhe entre agarrar a 0° ou 180° (mantendo a mesma diferença angular)
% para minimizar o desvio do punho J6 relativamente a R_base.
    R1_a = envolverAngulo180(cfg.rBase + angPickMundo  + cfg.offsetAnguloGarraDeg);
    R2_a = envolverAngulo180(cfg.rBase + angPlaceMundo + cfg.offsetAnguloGarraDeg);

    R1_b = envolverAngulo180(R1_a + 180.0);
    R2_b = envolverAngulo180(R2_a + 180.0);

    custoA = max(abs(envolverAngulo180(R1_a - cfg.rBase)), abs(envolverAngulo180(R2_a - cfg.rBase)));
    custoB = max(abs(envolverAngulo180(R1_b - cfg.rBase)), abs(envolverAngulo180(R2_b - cfg.rBase)));

    if custoA <= custoB
        R_pick  = R1_a;
        R_place = R2_a;
    else
        R_pick  = R1_b;
        R_place = R2_b;
    end
end

function ok = verificarAlcancePickPlace(robCOMM, X_pick, Y_pick, R_pick, X_place, Y_place, R_place, cfg)
% Consulta o controlador Fanuc via Check_Pos para garantir que ambos os alvos são alcançáveis.
    if cfg.modoSimulacao || isempty(robCOMM)
        ok = true;
        return;
    end

    stPickSeg  = Check_Pos(robCOMM, X_pick,  Y_pick,  cfg.zSeguro, cfg.wVertical, cfg.pVertical, R_pick);
    stPick     = Check_Pos(robCOMM, X_pick,  Y_pick,  cfg.zPegar,  cfg.wVertical, cfg.pVertical, R_pick);
    stPlaceSeg = Check_Pos(robCOMM, X_place, Y_place, cfg.zSeguro, cfg.wVertical, cfg.pVertical, R_place);
    stPlace    = Check_Pos(robCOMM, X_place, Y_place, cfg.zPousar, cfg.wVertical, cfg.pVertical, R_place);

    ok = ~contains(stPickSeg,  'NOK', 'IgnoreCase', true) && ...
         ~contains(stPick,     'NOK', 'IgnoreCase', true) && ...
         ~contains(stPlaceSeg, 'NOK', 'IgnoreCase', true) && ...
         ~contains(stPlace,    'NOK', 'IgnoreCase', true);
end

%% ==================== CONVERSÃO HOMOGRAFIA E UTILITÁRIOS ====================

function [x_mm, y_mm] = pixelParaMesa(x_px, y_px, tform)
% Converte coordenadas em píxeis da imagem completa para milímetros no referencial do robô.
    ptsMM = transformPointsForward(tform, [x_px(:), y_px(:)]);
    x_mm = ptsMM(:, 1);
    y_mm = ptsMM(:, 2);
end

function u = normalizarVetor(v)
    n = norm(v);
    if n < 1e-9
        u = [1, 0];
    else
        u = v / n;
    end
end

function a = envolverAngulo180(ang)
    a = mod(ang + 180.0, 360.0) - 180.0;
end

%% ==================== EXECUÇÃO FANUC (FANUCTOOLBOX) ====================

function recolha = configurarPosicaoRecolha(robCOMM, jInit, posInit, tform, cameraParams, cfg)
% Verifica se a posição inicial do robô está fora do campo de visão da câmara.
    recolha = struct('usarJuntas', false, 'joints', jInit, ...
                     'cart', [cfg.posRecolhaCart, cfg.wVertical, cfg.pVertical, cfg.rBase]);

    imgSize = cameraParams.ImageSize; % [altura, largura]
    altCalib  = imgSize(1);
    largCalib = imgSize(2);

    posPx = transformPointsInverse(tform, posInit(1, 1:2));
    margem = 30;
    dentroFOV = posPx(1) >= -margem && posPx(1) <= (largCalib + margem) && ...
                posPx(2) >= -margem && posPx(2) <= (altCalib  + margem);

    if ~dentroFOV
        recolha.usarJuntas = true;
        recolha.joints = jInit;
    else
        % Garantir posição cartesiana de recolha alcançável fora da área da câmara
        st = Check_Pos(robCOMM, recolha.cart(1), recolha.cart(2), recolha.cart(3), ...
                       recolha.cart(4), recolha.cart(5), recolha.cart(6));
        if contains(st, 'NOK', 'IgnoreCase', true)
            recolha.cart(1) = posInit(1, 1);
            recolha.cart(2) = posInit(1, 2);
            recolha.cart(3) = max(posInit(1, 3), cfg.zSeguro + 60.0);
        end
    end
end

function executarPickAndPlaceFanuc(robCOMM, jogada, recolha, cfg)
% Sequência completa de Pick (Lado Esquerdo) -> Place (Lado Direito) -> Recolha.
    W = cfg.wVertical;
    P = cfg.pVertical;

    % --- 1. PICK (Lado Esquerdo) ---
    Gripper_Open(robCOMM, 1);
    pause(cfg.tempoGarra);

    moverCartAbs(robCOMM, jogada.X_pick, jogada.Y_pick, cfg.zSeguro, W, P, jogada.R_pick, cfg.velViagem);
    moverCartAbs(robCOMM, jogada.X_pick, jogada.Y_pick, cfg.zPegar,  W, P, jogada.R_pick, cfg.velAproximacao);

    Gripper_Close(robCOMM, 1);
    pause(cfg.tempoGarra);

    moverCartAbs(robCOMM, jogada.X_pick, jogada.Y_pick, cfg.zSeguro, W, P, jogada.R_pick, cfg.velAproximacao);

    % --- 2. PLACE (Lado Direito) ---
    moverCartAbs(robCOMM, jogada.X_place, jogada.Y_place, cfg.zSeguro, W, P, jogada.R_place, cfg.velViagem);
    moverCartAbs(robCOMM, jogada.X_place, jogada.Y_place, cfg.zPousar, W, P, jogada.R_place, cfg.velAproximacao);

    Gripper_Open(robCOMM, 1);
    pause(cfg.tempoGarra);

    moverCartAbs(robCOMM, jogada.X_place, jogada.Y_place, cfg.zSeguro, W, P, jogada.R_place, cfg.velAproximacao);

    % --- 3. RECOLHA FORA DO CAMPO DE VISÃO DA CÂMARA ---
    recolherForaCamara(robCOMM, recolha, cfg);
end

function moverCartAbs(robCOMM, x, y, z, w, p, r, vel)
% Executa Mov_Cart_Abs com a assinatura exata de 16 argumentos da fanuctoolbox.
    Mov_Cart_Abs(robCOMM, x, y, z, w, p, r, 0, 1, 1, 0, 0, 0, 1, vel, 1);
    WaitForFanucToStop(robCOMM);
end

function recolherForaCamara(robCOMM, recolha, cfg)
    if recolha.usarJuntas
        j = recolha.joints;
        Mov_Joints(robCOMM, j(1), j(2), j(3), j(4), j(5), j(6), 0, cfg.velJuntas, 1);
        WaitForFanucToStop(robCOMM);
    else
        c = recolha.cart;
        moverCartAbs(robCOMM, c(1), c(2), c(3), c(4), c(5), c(6), cfg.velViagem);
    end
end

function fecharComSeguranca(robCOMM)
    try
        if isstruct(robCOMM) && isfield(robCOMM, 'handle') && ...
           ~isempty(robCOMM.handle) && isvalid(robCOMM.handle)
            Comm_Close(robCOMM);
            fprintf('Comunicação com o Fanuc fechada com segurança.\n');
        end
    catch ME
        warning('jogo_domino:ErroFecho', 'Erro ao fechar comunicação: %s', ME.message);
    end
end

%% ==================== VISUALIZAÇÃO DE DEPURAÇÃO ====================

function atualizarVisualizacao(hFig, img, meioX, dominosEsq, dominosDir, extremidades, jogada, cfg)
    if ~ishandle(hFig)
        return;
    end
    figure(hFig);
    imshow(img);
    hold on;

    [altImg, ~, ~] = size(img);
    plot([meioX, meioX], [1, altImg], 'c--', 'LineWidth', 2);
    text(meioX / 2, 22, 'ESQUERDA: Banco de Peças', 'Color', 'c', ...
         'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
    text(meioX + meioX / 2, 22, 'DIREITA: Montagem', 'Color', 'c', ...
         'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');

    % Desenhar peças disponíveis (esquerda)
    for i = 1:numel(dominosEsq)
        d = dominosEsq(i);
        cor = 'y';
        if ~isempty(jogada) && d.id == jogada.peca.ID
            cor = 'g';
        end
        plot([d.centro1_px(1), d.centro2_px(1)], [d.centro1_px(2), d.centro2_px(2)], ...
             '-', 'Color', cor, 'LineWidth', 2);
        text(d.centro1_px(1), d.centro1_px(2), num2str(d.num1), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'r', 'HorizontalAlignment', 'center');
        text(d.centro2_px(1), d.centro2_px(2), num2str(d.num2), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'b', 'HorizontalAlignment', 'center');
    end

    % Desenhar montagem atual (direita)
    for i = 1:numel(dominosDir)
        d = dominosDir(i);
        plot([d.centro1_px(1), d.centro2_px(1)], [d.centro1_px(2), d.centro2_px(2)], ...
             'm-', 'LineWidth', 2);
        text(d.centro1_px(1), d.centro1_px(2), num2str(d.num1), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'r', 'HorizontalAlignment', 'center');
        text(d.centro2_px(1), d.centro2_px(2), num2str(d.num2), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'b', 'HorizontalAlignment', 'center');
    end

    % Desenhar alvo planeado na montagem
    if ~isempty(jogada)
        plot(jogada.alvoPx(1), jogada.alvoPx(2), 'g+', 'MarkerSize', 14, 'LineWidth', 2);
        plot([jogada.c1Px(1), jogada.c2Px(1)], [jogada.c1Px(2), jogada.c2Px(2)], ...
             'g-', 'LineWidth', 3);
        text(jogada.alvoPx(1), jogada.alvoPx(2) - 24, ...
             sprintf('ALVO [%d|%d]', jogada.peca.ValorA, jogada.peca.ValorB), ...
             'Color', 'g', 'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
    end

    if isempty(extremidades)
        titulo = 'Montagem vazia []';
    else
        titulo = sprintf('Extremidades livres: [%d, %d] | Peças banco: %d', ...
                         extremidades(1), extremidades(2), numel(dominosEsq));
    end
    if cfg.modoSimulacao
        titulo = ['[SIMULAÇÃO] ' titulo];
    end
    title(titulo, 'FontSize', 12);
    hold off;
    drawnow;
end

