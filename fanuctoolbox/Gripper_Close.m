function Gripper_Close(robCOMM, robot)
if nargin < 2
    robot = 1;
end
if robCOMM.handle.NumBytesAvailable > 0
    read(robCOMM.handle, robCOMM.handle.NumBytesAvailable);
end
if robot == 1
    write(robCOMM.handle, uint8(sprintf('SETDIO\n2 1 1\n'))); % RO[1]=ON
    waitForAck(robCOMM.handle);
    pause(0.25);
    write(robCOMM.handle, uint8(sprintf('SETDIO\n2 2 0\n'))); % RO[2]=OFF
    waitForAck(robCOMM.handle);
end
if robot == 2
    write(robCOMM.handle, uint8(sprintf('SETDIO\n1 7 0\n')));
end
end

function waitForAck(h)
t0 = tic;
while h.NumBytesAvailable == 0 && toc(t0) < 0.3
    pause(0.01);
end
if h.NumBytesAvailable > 0
    read(h, h.NumBytesAvailable);
end
end