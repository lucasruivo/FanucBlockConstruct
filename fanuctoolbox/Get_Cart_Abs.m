function Pos = Get_Cart_Abs(robCOMM)
if robCOMM.handle.NumBytesAvailable > 0
    read(robCOMM.handle, robCOMM.handle.NumBytesAvailable);
end
write(robCOMM.handle, uint8(sprintf('GETCRCPOS\n')));

t0 = tic;
while robCOMM.handle.NumBytesAvailable == 0 && toc(t0) < 2
    pause(0.01);
end
pause(0.05);

Pos = [];
if robCOMM.handle.NumBytesAvailable > 0
    raw = char(read(robCOMM.handle, robCOMM.handle.NumBytesAvailable, 'char'));
    lines = splitlines(raw);
    for k = 1:numel(lines)
        vals = str2num(lines{k}); %#ok<ST2NM>
        if numel(vals) == 3
            Pos = [Pos; vals]; %#ok<AGROW>
        end
    end
end
end