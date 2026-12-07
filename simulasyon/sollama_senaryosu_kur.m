function senaryo = sollama_senaryosu_kur(no, kisa_kod, baslik, tanim, v0, hedef_hiz, trafik, ek_ayar)
% SOLLAMA_SENARYOSU_KUR S1-S4 otoyol sollama senaryolari icin ortak sablon.
    if nargin < 8 || isempty(ek_ayar); ek_ayar = struct(); end

    params.LF   = 1.11;             % Agirlik merkezinden on dingile uzaklik (m)
    params.LR   = 1.74;             % Agirlik merkezinden arka dingile uzaklik (m)
    params.L_FC = 2.15;             % Aracin fiziksel on uzunlugu (m)
    params.L_RC = 2.77;             % Aracin fiziksel arka uzunlugu (m)
    params.W_LC = 0.93;             % Aracin sol yarim genisligi (m)
    params.W_RC = 0.93;             % Aracin sag yarim genisligi (m)

    % 4-DOF Dinamik Bisiklet Modeli Parametreleri
    params.M   = 1650;              % Arac kutlesi (kg)
    params.IZ  = 3234;              % Savrulma eylemsizlik momenti (kg*m^2)
    params.CAF = 150000;            % On lastik kose donus direngenligi (N/rad)
    params.CAR = 150000;            % Arka lastik kose donus direngenligi (N/rad)

    % Fiziksel Eyleyici ve Guvenlik Sinirlari
    params.EPSILON        = 0.5;            % CBF guvenlik faktoru
    params.A_L            = 0.3 * 9.81;     % Maksimum boylamsal ivme/frenleme (m/s^2)
    params.DELTA_MAX      = 15 * pi / 180;  % Maksimum on tekerlek direksiyon acisi (rad)
    params.DELTA_RATE_MAX = 25 * pi / 180;  % Maksimum direksiyon acisal hizi (rad/s)

    % Ortak Referans Yumusatma Filtresi Parametreleri (Kritik Sonumlu 2. Derece)
    params.REF_OMEGA = 1.1;         % Dogal frekans (rad/s)
    params.REF_ZETA  = 1.0;         % Sonum orani (sifir asim / critically damped)

    % Boylamsal CLF ve CBF Parametreleri (2 Degiskenli QP: u_QP = [a; delta_v])
    params.ALPHA_V  = 1.7;
    params.GAMMA_FC = 1.0;
    params.GAMMA_FT = 1.0;
    params.GAMMA_BT = 1.0;
    params.P_V      = 0.1;

    % Nominal model (tum yanal kontrolculere ayni nominal deger verilir)
    params.CAF_NOM = params.CAF;
    params.CAR_NOM = params.CAR;
    params.LANE_WIDTH = 3.0;        % Serit genisligi (m)
    params.LOOKAHEAD_BLOCK = 55.0;  % Onde yavas arac algilama mesafesi (m)

    % Senaryoya ozel parametre guncellemeleri
    if isfield(ek_ayar, 'CAF'); params.CAF = ek_ayar.CAF; end
    if isfield(ek_ayar, 'CAR'); params.CAR = ek_ayar.CAR; end
    if isfield(ek_ayar, 'LOOKAHEAD_BLOCK'); params.LOOKAHEAD_BLOCK = ek_ayar.LOOKAHEAD_BLOCK; end

    w = params.LANE_WIDTH;

    senaryo = struct();
    senaryo.no = no;
    senaryo.kod_adi = sprintf('senaryo%d', no);
    senaryo.kisa_kod = kisa_kod;
    senaryo.baslik = baslik;
    senaryo.tanim = tanim;
    senaryo.sollama = true;
    senaryo.dt = 0.05;
    senaryo.simulasyon_suresi = 40.0;
    senaryo.hedef_hiz = hedef_hiz;
    senaryo.ego_baslangic = [0, -w, 0, v0];

    senaryo.arac = params;
    senaryo.arac.maks_direksiyon_acisi = params.DELTA_MAX;
    senaryo.arac.min_direksiyon_acisi  = -params.DELTA_MAX;
    senaryo.arac.maks_direksiyon_hizi  = params.DELTA_RATE_MAX;
    senaryo.arac.rk4_alt_adim = 10;

    if isfield(ek_ayar, 'acil_fren')
        senaryo.acil_fren = ek_ayar.acil_fren;
    else
        senaryo.acil_fren = struct('triggered',false,'veh_idx',0,'trigger_t',inf, ...
            'start_t',inf,'dur',0,'accel',0,'min_v',0,'post_v_target',0);
    end

    senaryo.engeller = [];
    for i = 1:size(trafik, 1)
        arac = create_surr(trafik(i,1), trafik(i,2), trafik(i,3));
        arac.psi = 0;
        arac.ad  = sprintf('Trafik %d', i);
        senaryo.cevre_araclar(i) = arac;
    end

    x_son = 1300;
    if isfield(ek_ayar, 'yol_son_x'); x_son = ek_ayar.yol_son_x; end
    x = (-120:1:x_son)';
    bir = ones(size(x));
    senaryo.referans_yol    = [x, -w*bir, 0*bir, inf(size(x)), 0*bir];
    senaryo.yol_sol_sinir   = [x,  1.5*w*bir];
    senaryo.yol_sag_sinir   = [x, -1.5*w*bir];
    senaryo.serit_cizgileri = {[x, -0.5*w*bir], [x, 0.5*w*bir]};
end

function veh = create_surr(x, y, v_target)
    veh.x        = x;
    veh.y        = y;
    veh.v        = v_target;
    veh.v_target = v_target;
    veh.a        = 0;
    veh.vy       = 0;
    veh.hist_x   = [];
    veh.hist_y   = [];
end
