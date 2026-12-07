function senaryo = senaryo3()
% SENARYO3 S3: Yagmurlu Hava (%50 Tutunma Kaybi, Plant Ca = 75 kN/rad, Nom = 150 kN/rad)
    w = 3.0;
    % S1 ile birebir ayni trafik (sadece tutunma kaybinin etkisi izole edilir)
    trafik = [
         45, -w, 11.0;
        260, -w, 13.0;
        -35,  0, 15.0;
        140,  0, 13.5;
        -45,  w, 22.0;
        380,  w, 22.0;
    ];
    ek = struct('CAF', 75000, 'CAR', 75000);
    senaryo = sollama_senaryosu_kur(3, 'S3', ...
        'S3: Yagmurlu Zemin (%50 Tutunma Kaybi, Ca = 75 kN/rad)', ...
        'Islak zeminde %50 lastik rijitligi kaybi altinda model belirsizligi gurbuzluk testi.', ...
        14.0, 22.0, trafik, ek);
end
