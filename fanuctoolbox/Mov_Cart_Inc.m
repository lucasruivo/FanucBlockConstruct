function Mov_Cart_Inc(robCOMM,X,Y,Z,W,P,R,Md)
string = num2str([X Y Z W P R Md]);
msg = sprintf('MOVTOCINC\n%s\n', string);
write(robCOMM.handle, uint8(msg));
end