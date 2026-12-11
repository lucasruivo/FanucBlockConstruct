function Comm_Close(robCOMM)
% INPUTS: The comunication that we want to close.
% 
% DESCRIPTION: This function will close the connection with the
% comunication
%
% Version 1, Tomiła Tyczyńska, Daniel Costa, 2015, LAR, UA, Portugal.
%--------------------------------------------------------------------


%CLOSE THE CONNECTION TO THE SERVER:
if isfield(robCOMM, 'handle') && ~isempty(robCOMM.handle)
    delete(robCOMM.handle);
end
clear robCOMM;
end
