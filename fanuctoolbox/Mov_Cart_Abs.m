function Mov_Cart_Abs(robCOMM,X,Y,Z,W,P,R,R1,R2,R3,R4,R5,R6,Ty,Sp,Md)
string = num2str([X Y Z W P R R1 R2 R3 R4 R5 R6 Ty Sp Md]);
msg = sprintf('MOVTOCPOS\n%s\n', string);
write(robCOMM.handle, uint8(msg));
end