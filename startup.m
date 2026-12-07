% STARTUP.M - MKM 505E Proje Yollarini Otomatik Ekler
% Bu dosya MATLAB mkm_proje dizininde acildiginda veya 'startup' yazildiginda
% proje_yollari() uzerinden tum alt modulleri (utils, simulasyon, ui, mpc, cbf,
% lqr, ndi, smc, cikti) arama yoluna ekler.

kok_dizin = fileparts(mfilename('fullpath'));
if isempty(kok_dizin); kok_dizin = pwd; end

addpath(kok_dizin);
proje_yollari();

fprintf('=================================================================\n');
fprintf(' MKM 505E: Otonom Arac Kontrol Modulleri Basariyla Eklendi.\n');
fprintf(' Calistirmak icin: main (veya test)\n');
fprintf('=================================================================\n');
