function senaryo = senaryo2()
% SENARYO2 S2: Yuksek Hiz (Kuru Asfalt, 18 -> 30 m/s, Ca = 150 kN/rad)
    w = 3.0;
    trafik = [
          55, -w, 14.0; % Sag serit: ilk sollamayi tetikler
         360, -w, 16.0; % Sag serit
         -45,  0, 19.0; % Orta serit: arkadan gelen arac (bt)
         185,  0, 16.0; % Orta serit: 2. sollama & 30 m/s donusu
        -105,  w, 30.0; % Sol serit: soldan hizla gecer (e=0 testi)
         550,  w, 30.0; % Sol serit: hizli arac
    ];
    ek = struct('LOOKAHEAD_BLOCK', 85.0, 'yol_son_x', 1850);
    senaryo = sollama_senaryosu_kur(2, 'S2', ...
        'S2: Yuksek Hiz (Kuru Asfalt, 18 -> 30 m/s)', ...
        'Yuksek hizda (30 m/s) dinamik kararlilik ve genisletilmis on algilama ile coklu sollama.', ...
        18.0, 30.0, trafik, ek);
end
