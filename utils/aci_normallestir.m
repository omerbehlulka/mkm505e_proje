function norm_aci = aci_normallestir(aci)
% ACI_NORMALLESTIR Verilen aciyi [-pi, pi] radyan araligina indirger.
%
%   norm_aci = aci_normallestir(aci)
%
% Girdiler:
%   aci      : Donusturulecek aci (radyan)
%
% Ciktilar:
%   norm_aci : [-pi, pi] araligina normalize edilmis aci (radyan)
%
% Bu fonksiyon tum kontrol yontemleri (MPC, CBF, LQR, NDI, SMC) ve
% arac kinemematik/dinamik modelleri tarafindan ortak kullanilir.
%
% MKM 505E - Gelismis Kontrol Yontemleri

    norm_aci = mod(aci + pi, 2*pi) - pi;
    % Sayisal sinir durum duzeltmesi (-pi yerine +pi olmamasi icin)
    if norm_aci <= -pi
        norm_aci = norm_aci + 2*pi;
    end
end
