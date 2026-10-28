% STARTUP.M - MKM 505E Proje Yollarini Otomatik Ekler
% Bu dosya MATLAB mkm_proje dizininde acildiginda veya 'startup' yazildiginda
% tum alt modulleri (ui, mpc, cbf, cikti, lqr, ndi, smc) arama yoluna ekler.

kok_dizin = fileparts(mfilename('fullpath'));
if isempty(kok_dizin); kok_dizin = pwd; end

addpath(kok_dizin);
addpath(fullfile(kok_dizin, 'utils'));
addpath(fullfile(kok_dizin, 'ui'));
addpath(fullfile(kok_dizin, 'mpc'));
addpath(fullfile(kok_dizin, 'cbf'));
addpath(fullfile(kok_dizin, 'lqr'));
addpath(fullfile(kok_dizin, 'ndi'));
addpath(fullfile(kok_dizin, 'smc'));
addpath(fullfile(kok_dizin, 'cikti'));

fprintf('=================================================================\n');
fprintf(' MKM 505E: Otonom Arac Kontrol Modulleri Basariyla Eklendi.\n');
fprintf(' Calistirmak icin: main (veya test)\n');
fprintf('=================================================================\n');
