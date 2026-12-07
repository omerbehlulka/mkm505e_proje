function senaryo = senaryo4()
% SENARYO4 S4: Acil Kacinma / Manevra Iptali (L -> BL) + Toparlanma Sollamasi (L)
    w = 3.0;
    trafik = [
         52, -w, 12.5;  % Sag serit: ilk sollamayi tetikler, BL donusune yer birakir
        260, -w, 13.0;  % Sag serit
        -90,  0, 13.0;  % Orta serit: geriden gelir, toparlanma sollamasini kapatmaz
         34,  0, 15.0;  % Orta serit: basta e=1, t=1.0s ani frenle e=0 -> BL
        -20,  w, 20.0;  % Sol serit
        320,  w, 22.0;  % Sol serit
    ];
    acil_fren = struct('triggered', false, 'veh_idx', 4, 'trigger_t', 1.0, ...
        'start_t', inf, 'dur', 2.5, 'accel', -6.0, 'min_v', 4.0, 'post_v_target', 9.0);
    ek = struct('acil_fren', acil_fren);
    senaryo = sollama_senaryosu_kur(4, 'S4', ...
        'S4: Acil Kacinma (L -> BL Iptal & Toparlanma)', ...
        'Sollama sirasinda hedef seritteki on aracin ani freni (a = -6 m/s^2) ile manevra iptali ve toparlanma.', ...
        14.0, 22.0, trafik, ek);
end
