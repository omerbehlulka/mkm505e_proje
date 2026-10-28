function varargout = mkm_arayuz(varargin)
% MKM_ARAYUZ - Otonom Arac Kontrol Kokpiti Baslatici
%
% Bu fonksiyon tum proje yollarini (/ui, /utils, /mpc, /cbf, /cikti)
% MATLAB arama yoluna ekler ve /ui/mkm_arayuz_kokpit arayuzunu baslatir.
%
% MKM 505E - Gelismis Kontrol Yontemleri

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

    [varargout{1:nargout}] = mkm_arayuz_kokpit(varargin{:});
end
