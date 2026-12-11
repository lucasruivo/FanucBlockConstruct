function Status = Check_Pos(robCOMM,X,Y,Z,W,P,R)
if robCOMM.handle.NumBytesAvailable > 0
    read(robCOMM.handle, robCOMM.handle.NumBytesAvailable);
end
string = num2str([X Y Z W P R]);
msg = sprintf('CHECKCPOS\n%s\n', string);
write(robCOMM.handle, uint8(msg));
Status = [char(readline(robCOMM.handle)), newline];
end