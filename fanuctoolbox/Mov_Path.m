function Mov_Path(robCOMM, Speed)
string = num2str(Speed);
msg = sprintf('MOVTHPTH\n%s\n', string);
write(robCOMM.handle, uint8(msg));
end