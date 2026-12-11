function Set_Path(robCOMM,P1,P2,P3,P4)
P = [P1 P2 P3 P4];
string = num2str(P);
msg = sprintf('SETPATH\n%s\n', string);
write(robCOMM.handle, uint8(msg));
end