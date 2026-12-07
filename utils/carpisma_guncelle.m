function carpilanlar = carpisma_guncelle(carpilanlar, arac, nesneler)
% CARPISMA_GUNCELLE Ego aracin ortustugu nesnelerin adlarini listeye ekler.
%
%   carpilanlar = carpisma_guncelle(carpilanlar, arac, nesneler)
%
% Girdiler:
%   carpilanlar : Daha once carpilan nesne adlari (hucre dizisi)
%   arac        : AracModel nesnesi
%   nesneler    : x, y ve ad alanlari olan engel veya cevre arac dizisi
%
% Ciktilar:
%   carpilanlar : Yeni carpilan nesneler eklenmis hucre dizisi
%
% Ego govde cercevesinde dikdortgen ortusme testi yapilir. Engel boyutu tanimli
% olmadigindan nesneler ego ile ayni boyutta kabul edilir.
%
% MKM 505E - Gelismis Kontrol Yontemleri

    for i = 1:length(nesneler)
        dx = nesneler(i).x - arac.x;
        dy = nesneler(i).y - arac.y;
        boyuna = cos(arac.psi) * dx + sin(arac.psi) * dy;
        yanal  = -sin(arac.psi) * dx + cos(arac.psi) * dy;
        if abs(boyuna) < arac.UZUNLUK && abs(yanal) < arac.GENISLIK && ~any(strcmp(carpilanlar, nesneler(i).ad))
            carpilanlar{end+1} = nesneler(i).ad; %#ok<AGROW>
        end
    end
end
