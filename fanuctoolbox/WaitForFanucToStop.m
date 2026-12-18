function ok = WaitForFanucToStop(robCOMM, timeoutSeg)
if nargin < 2 || isempty(timeoutSeg)
    timeoutSeg = 120;
end
ok = false;
disp('Waiting for robCOMM...')
t0 = tic;
while toc(t0) < timeoutSeg
    if robCOMM.handle.NumBytesAvailable > 0
        msg = strtrim(char(readline(robCOMM.handle)));
        disp(['robCOMM reply: ' msg])
        if strcmp(msg, '1') || strcmpi(msg, 'OK')
            ok = true;
            return;
        elseif contains(msg, 'NOK', 'IgnoreCase', true)
            warning('WaitForFanucToStop: movimento rejeitado pelo controlador (%s).', msg);
            ok = false;
            return;
        end
    else
        pause(0.05);
    end
end
warning('WaitForFanucToStop: timeout (%.0f s) ao aguardar fim do movimento.', timeoutSeg);
end