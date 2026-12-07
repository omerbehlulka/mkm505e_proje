function varargout = mkm_arayuz(varargin)
% MKM_ARAYUZ - Otonom Arac Kontrol Kokpiti Baslatici
%
% Bu fonksiyon proje_yollari() ile tum proje yollarini MATLAB arama yoluna
% ekler ve /ui/mkm_arayuz_kokpit arayuzunu baslatir.
%
% MKM 505E - Gelismis Kontrol Yontemleri

    kok_dizin = fileparts(mfilename('fullpath'));
    if isempty(kok_dizin); kok_dizin = pwd; end

    addpath(kok_dizin);
    proje_yollari();

    [varargout{1:nargout}] = mkm_arayuz_kokpit(varargin{:});
end
