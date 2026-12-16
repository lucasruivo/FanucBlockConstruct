clear; clc; close all;

pasta = 'fotos_calibracao';
if ~exist(pasta, 'dir')
    mkdir(pasta);
end

if ispc
    vid = videoinput('winvideo', 1, 'YUY2_640x480');
    set(vid, 'ReturnedColorspace', 'rgb');
    src = getselectedsource(vid);
    % Desligar exposição automática e baixar o tempo de exposição (ajusta entre -4 e -8)
    if isprop(src, 'ExposureMode'), src.ExposureMode = 'manual'; end
    if isprop(src, 'Exposure'), src.Exposure = -6; end
    if isprop(src, 'Brightness'), src.Brightness = 100; end
    preview(vid);
else
    cam = webcam(2);
    % Ver no terminal que propriedades a tua câmara USB suporta:
    disp(cam);
    % Se suportar Exposure / Brightness / Gain, ajusta manualmente:
    if isprop(cam, 'ExposureMode'), cam.ExposureMode = 'manual'; end
    if isprop(cam, 'Exposure'), cam.Exposure = -6; end       % Valores mais negativos = imagem mais escura
    if isprop(cam, 'Brightness'), cam.Brightness = 80; end   % Reduz o brilho geral
    preview(cam);
end

disp('=== CAPTURA DE FOTOS PARA CALIBRAÇÃO INTRÍNSECA ===');
disp('Posiciona o tabuleiro de xadrez em vários locais e inclinações na mesa.');
disp('Prime [ENTER] para guardar uma foto, ou escreve "q" + [ENTER] para terminar.');

contador = 0;
while true
    resp = input(sprintf('Foto #%d -> Prime ENTER para capturar (ou "q" para sair): ', contador + 1), 's');
    if strcmpi(strtrim(resp), 'q')
        break;
    end
    
    if ispc
        img = getsnapshot(vid);
    else
        img = snapshot(cam);
    end
    
    contador = contador + 1;
    nomeFicheiro = fullfile(pasta, sprintf('calib_%02d.png', contador));
    imwrite(img, nomeFicheiro);
    fprintf('Guardada: %s\n', nomeFicheiro);
end

% 3. Libertar a câmara
if ispc
    closepreview(vid);
    delete(vid);
else
    closePreview(cam);
    clear cam;
end
fprintf('Captura concluída! Total de fotos guardadas: %d\n', contador);