function ok = WaitForFanucToStop(robCOMM, timeoutSec)
if nargin < 2 || isempty(timeoutSec)
    timeoutSec = 120;
end
ok = false;
disp('Waiting for robCOMM...')
t0 = tic;
buffer = '';
showedMoving = false;

while toc(t0) < timeoutSec
    nBytes = robCOMM.handle.NumBytesAvailable;
    if nBytes > 0
        chunk = char(read(robCOMM.handle, nBytes, 'char'));
        buffer = [buffer, reshape(chunk, 1, [])]; %#ok<AGROW>

        if ~showedMoving && contains(buffer, 'Moving...')
            disp('robCOMM reply: Moving...')
            showedMoving = true;
        end

        % Controller terminates the final completion reply ('1', 'OK', or 'NOK') with LF (\n)
        if contains(buffer, newline)
            cleaned = strtrim(erase(buffer, 'Moving...'));
            if isempty(cleaned)
                % Received only 'Moving...\n'; keep waiting for the final '1' / 'OK'
                buffer = '';
                continue;
            end

            disp(['robCOMM reply: ' cleaned])
            if contains(cleaned, 'NOK', 'IgnoreCase', true)
                warning('WaitForFanucToStop: motion rejected by controller (%s).', cleaned);
                ok = false;
                return;
            elseif strcmp(cleaned, '1') || endsWith(cleaned, '1') || ...
                   strcmpi(cleaned, 'OK') || endsWith(upper(cleaned), 'OK')
                ok = true;
                return;
            else
                % Intermediate informational line; clear and keep waiting for final ACK
                buffer = '';
            end
        end
    else
        pause(0.03);
    end
end
warning('WaitForFanucToStop: timeout (%.0f s) waiting for motion completion.', timeoutSec);
end