function senaryo = senaryo1()
% SENARYO1 S1: Nominal (Kuru Asfalt, 14 -> 22 m/s, Rev1 Trafik, Ca = 150 kN/rad)
    w = 3.0;
    trafik = [
         45, -w, 11.0;  % Sag serit: ilk sollamayi tetikler
        260, -w, 13.0;  % Sag serit
        -35,  0, 15.0;  % Orta serit: arkadan gelen arac (bt)
        140,  0, 13.5;  % Orta serit: 2. sollamayi & CBF frenini tetikler
        -45,  w, 22.0;  % Sol serit: t~15s'de yanimizdan hizla gecer (e=0 testi)
        380,  w, 22.0;  % Sol serit: hizli arac
    ];
    senaryo = sollama_senaryosu_kur(1, 'S1', ...
        'S1: Nominal (Kuru Asfalt, 14 -> 22 m/s)', ...
        'Kuru asfalt (Ca = 150 kN/rad) uzerinde 6 aracli coklu otoyol sollamasi.', ...
        14.0, 22.0, trafik);
end
