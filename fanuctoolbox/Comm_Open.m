function robCOMM = Comm_Open(port, ip)
% INPUTS: The port and IP of the comunication.
% 
% OUTPUT: This functions gives us a robCOOM wich is a variable with the
% comunication.
%
% DESCRIPTION: This function will create a comunication TCP/IP
%
% Version 1, Tomiła Tyczyńska, Daniel Costa, 2015, LAR, UA, Portugal.
%--------------------------------------------------------------------

robCOMM.port = port;
robCOMM.ip = ip;
robCOMM.handle = tcpclient(robCOMM.ip, robCOMM.port, 'Timeout', 2);
configureTerminator(robCOMM.handle, 'LF');
end
