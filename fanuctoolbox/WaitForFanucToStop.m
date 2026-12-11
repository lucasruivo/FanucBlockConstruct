function WaitForFanucToStop(robCOMM)
disp('Waiting for robCOMM...')
t0 = tic;
while toc(t0) < 15
    if robCOMM.handle.NumBytesAvailable > 0
        msg = strtrim(char(readline(robCOMM.handle)));
        disp(['robCOMM reply: ' msg])
        if strcmp(msg, '1') || strcmpi(msg, 'OK') || contains(msg, 'NOK')
            return;
        end
    else
        pause(0.05);
    end
end
warning('WaitForFanucToStop: timeout ao aguardar fim do movimento.');
end