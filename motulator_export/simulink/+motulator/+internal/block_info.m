function info = block_info(code, name)
%BLOCK_INFO Data of a block of a control system of the library.
%   INFO = BLOCK_INFO(CODE, NAME) gives the data of the control-system block NAME
%   for the code CODE ('c' or 'matlab'), e.g., its inputs, the names of its
%   monitored signals (signals), and their groups (outputs, rows {name, signals}).
blocks = feval(['control_blocks_' code]);
for k = 1:numel(blocks)
    if strcmp(blocks{k}.name, name)
        info = blocks{k};
        return
    end
end
error('motulator:library', 'No block %s in the library.', name);
end
