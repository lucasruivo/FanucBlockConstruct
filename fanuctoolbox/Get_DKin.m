function Pos = Get_DKin(robCOMM,J1,J2,J3,J4,J5,J6)
if robCOMM.handle.NumBytesAvailable > 0
    read(robCOMM.handle, robCOMM.handle.NumBytesAvailable);
end
string = num2str([J1 J2 J3 J4 J5 J6]);
msg = sprintf('GETDIRKIN\n%s\n', string);
write(robCOMM.handle, uint8(msg));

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