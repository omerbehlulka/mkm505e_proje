function k = doyur(deger, alt_sinir, ust_sinir)
% DOYUR Bir sinyali verilen alt ve ust sinirlar arasinda doyumlar (Saturation/Clamping).
%
%   k = doyur(deger, alt_sinir, ust_sinir)
%
% Girdiler:
%   deger     : Giris sinyali veya matrisi
%   alt_sinir : Minimum izin verilen deger
%   ust_sinir : Maksimum izin verilen deger
%
% Ciktilar:
%   k         : Doyurulmus cikti: max(min(deger, ust_sinir), alt_sinir)
%
% MKM 505E - Gelismis Kontrol Yontemleri

    if nargin < 3
        error('DOYUR fonksiyonu 3 parametre gerektirir: deger, alt_sinir, ust_sinir');
    end
    k = max(min(deger, ust_sinir), alt_sinir);
end
