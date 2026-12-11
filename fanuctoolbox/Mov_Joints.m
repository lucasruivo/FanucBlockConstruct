function Mov_Joints(robCOMM,J1,J2,J3,J4,J5,J6,Ty,Sp,Md)
string = num2str([J1 J2 J3 J4 J5 J6 Ty Sp Md]);
msg = sprintf('MOVTOJPOS\n%s\n', string);
write(robCOMM.handle, uint8(msg));
end