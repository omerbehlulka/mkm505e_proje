function proje_yollari()
kok = fileparts(mfilename('fullpath'));
klasorler = {'utils','simulasyon','ui','mpc','cbf','lqr','ndi','smc','cikti'};
addpath(kok);
for i = 1:numel(klasorler)
    addpath(fullfile(kok,klasorler{i}));
end
end
