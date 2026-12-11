clear; close all; clc; clear robCOMM;

% 1. Ligar ao RobCOMM (usa '192.168.0.229' ou '192.168.0.230', o que respondeu ao ping)
robotIP = '192.168.0.230'; 
robCOMM = Comm_Open(4900, robotIP);
cleanupObj = onCleanup(@() Comm_Close(robCOMM));

% 2. Ler posição atual para confirmar comunicação
j = Get_Joints(robCOMM);
pos = Get_Cart_Abs(robCOMM);
disp('Juntas atuais:'); disp(j);
disp('Posição Cartesiana atual:'); disp(pos);

% 3. OBRIGATÓRIO NO ROBCOMM: Executar primeiro um movimento em Juntas
% (Envia a própria posição atual para desbloquear os movimentos cartesianos)
Mov_Joints(robCOMM, j(1), j(2), j(3), j(4), j(5), j(6), 0, 200, 1);
WaitForFanucToStop(robCOMM);

% 4. Testar movimento cartesiano incremental seguro (+20 mm em Z)
pos = Get_Cart_Abs(robCOMM); % pos(1,:) = [X Y Z], pos(2,:) = [W P R]
Mov_Cart_Abs(robCOMM, pos(1,1), pos(1,2), pos(1,3) + 20, ...
             pos(2,1), pos(2,2), pos(2,3), ...
             0, 1, 1, 0, 0, 0, 1, 200, 1);
WaitForFanucToStop(robCOMM);

% 5. Testar gripper
Gripper_Open(robCOMM,1);
pause(1);
Gripper_Close(robCOMM,1);

% 6. Fechar ligação
Comm_Close(robCOMM);