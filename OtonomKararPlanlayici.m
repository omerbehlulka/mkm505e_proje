classdef OtonomKararPlanlayici < handle
    % OTONOMKARARPLANLAYICI Tum otonom surus senaryolari ve kontrolculer icin ortak
    % Davranis Karar Mekanizmasi (Behavior Decision) ve Dinamik Waypoint Uretecidir.
    %
    % Bu sinif:
    %   1. Cevre Algılama: Ego aracın mevcut seridindeki ondeki engelleri ve
    %      komsu (sol/sag) seritlerdeki trafik araclarini tarar, takip mesafesi ve TTC hesaplar.
    %   2. Karar Mekanizmasi:
    %      - SERIT_KORUMA (Lane Keeping / Cruise): On serit aciksa hedef hizda surus.
    %      - HIZ_AZALTMA  (Following / ACC): Onde yavas arac var ve sollama guvenli degilse takip mesafesiyle yavaslama.
    %      - SOLLAMA_SOL  (Overtake Left): Sol serit bos ve onde engel/yavas arac varsa sola serit degistirme.
    %      - SAGA_DONUS   (Return Right): Sollanan araci gectikten sonra guvenli sekilde saga geri donus.
    %      - ACIL_DURMA   (Emergency Stop): Yol tamamen kapali ve manevra imkansizsa guvenli frenleme.
    %   3. Ortak Waypoint Ureteci:
    %      5. derece polinom (Quintic Polynomial) ile pürüzsüz C^2 surekli yanal
    %      gecis yorungeleri ve dinamik hedef yol matrisi [X, Y, Psi, R, C] uretir.
    %
    % MKM 505E - Gelismis Mekatronik Kontrol Yontemleri (Donem Projesi)

    properties
        sollama_durumu
        serit_referansi
        LANE_WIDTH              % Serit genisligi [m] (3.5 m)
        GUVENLI_TAKIP_SURESI    % Zaman basligi (Time headway, saniye) (1.8 s)
        MIN_TAKIP_MESAFESI      % Minimum durma mesafesi [m] (8.0 m)
        SOLLAMA_MESAFESI        % Sollama tetikleme on tarama mesafesi [m] (45.0 m)
        MANEVRA_UZUNLUGU        % Serit degistirme uzunlugu [m] (60.0 m)
        dinamik_waypoint_uret_aktif % Boolean: Benchmark yollarini koru (false) veya yerel yol uret (true)
        
        % Durum Bilgileri
        aktif_karar             % 'SERIT_KORUMA', 'HIZ_AZALTMA', 'SOLLAMA_SOL', 'SAGA_DONUS', 'ACIL_DURMA'
        karar_aciklamasi        % HUD ve telemetri icin durum metni
        hedef_serit_y           % Hedef serit merkez y koordinati [m]
        manevra_baslangic_x     % Aktif manevranin basladigi x konumu [m]
        manevra_aktif           % Boolean: Su anda aktif serit degistirme yapiliyor mu?
        sollandi_arac_id        % Sollanmakta olan aracin indeksi
    end

    methods
        function sollama_baslat(obj, y, hiz_limiti, hiz)
            obj.sollama_durumu = create_controller(y, hiz_limiti, hiz);
            obj.serit_referansi = create_ref_filter(y);
        end

        function [ref, hedef, ivme, ctrl, qp_ok, h_diag] = sollama_planla(obj, ego, trafik, t, dt, p)
            ctrl = obj.sollama_durumu;
            ctrl.cmd = decide_lane_command(ego, ctrl, trafik, t, p);
            [ivme, hedef, ctrl, qp_ok, h_diag] = sollama_cbf_adimi(ctrl, ego, trafik, t, p);
            ref = obj.serit_referansi;
            ref.ddy = p.REF_OMEGA^2*(hedef-ref.y) - 2*p.REF_ZETA*p.REF_OMEGA*ref.dy;
            obj.serit_referansi = update_ref_filter(ref, hedef, dt, p);
            obj.sollama_durumu = ctrl;
        end

        function obj = OtonomKararPlanlayici(parametreler)
            if nargin < 1 || isempty(parametreler)
                parametreler = struct();
            end
            obj.LANE_WIDTH           = obj.alan_oku(parametreler, 'LANE_WIDTH', 3.5);
            obj.GUVENLI_TAKIP_SURESI = obj.alan_oku(parametreler, 'GUVENLI_TAKIP_SURESI', 1.8);
            obj.MIN_TAKIP_MESAFESI   = obj.alan_oku(parametreler, 'MIN_TAKIP_MESAFESI', 8.0);
            obj.SOLLAMA_MESAFESI     = obj.alan_oku(parametreler, 'SOLLAMA_MESAFESI', 45.0);
            obj.MANEVRA_UZUNLUGU     = obj.alan_oku(parametreler, 'MANEVRA_UZUNLUGU', 60.0);
            obj.dinamik_waypoint_uret_aktif = obj.alan_oku(parametreler, 'dinamik_waypoint_uret_aktif', false);

            obj.aktif_karar         = 'SERIT_KORUMA';
            obj.karar_aciklamasi    = 'Serit Koruma ve Seyir Hizi';
            obj.hedef_serit_y       = 0.0;
            obj.manevra_baslangic_x = 0.0;
            obj.manevra_aktif       = false;
            obj.sollandi_arac_id    = 0;
        end

        function [guncel_referans_yol, onerilen_hiz, karar_bilgisi] = karar_ve_waypoint_uret( ...
                obj, ego, baz_referans_yol, hedef_seyir_hizi, engeller, cevre_araclar)
            % KARAR_VE_WAYPOINT_URET Algilama, karar verme ve pürüzsüz waypoint üretimini ortak gerceklestirir.
            %
            % Girdiler:
            %   ego              : Arac nesnesi (AracModel) ya da struct (x, y, psi, vx, v)
            %   baz_referans_yol : Senaryonun temel yol matrisi [X, Y, Psi, R, C]
            %   hedef_seyir_hizi : Kullanicinin talep ettigi nominal hiz [m/s]
            %   engeller         : Statik engeller dizisi
            %   cevre_araclar    : Dinamik trafik araclari dizisi
            %
            % Ciktilar:
            %   guncel_referans_yol : Kontrolcunun takip edecegi dinamik waypoint yolu [N x 5]
            %   onerilen_hiz        : Karara gore uyarlanmis hedef hiz [m/s]
            %   karar_bilgisi       : Arayuz HUD'u icin karar yapisi

            if nargin < 5; engeller = []; end
            if nargin < 6; cevre_araclar = []; end

            v_ego = ego.vx;
            x_ego = ego.x;
            y_ego = ego.y;

            % 1. Mevcut Serit Indeksini Bul (y eksenine gore)
            mevcut_serit_y = round(y_ego / obj.LANE_WIDTH) * obj.LANE_WIDTH;

            % 2. Ego Seridindeki Onde Bulunan En Yakin Nesneyi Tara
            [on_nesne, min_dx] = obj.ondeki_nesneyi_tara(x_ego, y_ego, engeller, cevre_araclar);

            % Guvenli takip mesafesi hesabi (Time-Headway Formulu)
            guvenli_mesafe = obj.MIN_TAKIP_MESAFESI + v_ego * obj.GUVENLI_TAKIP_SURESI;

            % 3. Karar Durum Makinesi (Behavior Decision FSM)
            onerilen_hiz = hedef_seyir_hizi;

            if ~isempty(on_nesne) && min_dx < obj.SOLLAMA_MESAFESI
                % Onde yavas veya duran bir engel/arac var
                dx = on_nesne.x - x_ego;
                v_on = on_nesne.v;

                % Sol serit musait mi?
                sol_serit_y = mevcut_serit_y + obj.LANE_WIDTH;
                [sol_bos, engel_sol] = obj.serit_guvenli_mi(x_ego, sol_serit_y, cevre_araclar, engeller);

                if sol_bos && ~obj.manevra_aktif
                    % Karar: SOLLAMA (Sola Gecis)
                    obj.aktif_karar = 'SOLLAMA_SOL';
                    obj.karar_aciklamasi = sprintf('Sollama Manevrasi (Hedef: %.1fm)', sol_serit_y);
                    obj.hedef_serit_y = sol_serit_y;
                    obj.manevra_baslangic_x = x_ego;
                    obj.manevra_aktif = true;
                    if isfield(on_nesne, 'id'); obj.sollandi_arac_id = on_nesne.id; end

                elseif ~sol_bos && ~obj.manevra_aktif
                    % Sol serit kapali -> Sollanamaz, HIZ AZALTILIP TAKIP EDILMELI
                    if dx <= guvenli_mesafe
                        obj.aktif_karar = 'HIZ_AZALTMA';
                        obj.karar_aciklamasi = sprintf('Hiz Azaltma & Takip (d: %.1fm)', dx);
                        % Hizi ondeki araca esitle veya guvenli fren yap
                        onerilen_hiz = min(hedef_seyir_hizi, max(v_on - 1.0, 0.0));
                    else
                        obj.aktif_karar = 'HIZ_AZALTMA';
                        obj.karar_aciklamasi = 'Takip Mesafesi Ayarlaniyor';
                        onerilen_hiz = min(hedef_seyir_hizi, v_on);
                    end
                end
            else
                % On serbest
                if obj.manevra_aktif
                    % Manevra bitis kontrolu
                    if (x_ego - obj.manevra_baslangic_x) >= obj.MANEVRA_UZUNLUGU && abs(y_ego - obj.hedef_serit_y) < 0.4
                        obj.manevra_aktif = false;
                        obj.aktif_karar = 'SERIT_KORUMA';
                        obj.karar_aciklamasi = 'Serit Koruma ve Seyir Hizi';
                    end
                else
                    % Eger sol seritteyse ve sag serit bos ise saga donus kontrolu
                    if mevcut_serit_y > 0.5
                        sag_serit_y = mevcut_serit_y - obj.LANE_WIDTH;
                        [sag_bos, ~] = obj.serit_guvenli_mi(x_ego, sag_serit_y, cevre_araclar, engeller);
                        if sag_bos
                            obj.aktif_karar = 'SAGA_DONUS';
                            obj.karar_aciklamasi = 'Saga Geri Donus';
                            obj.hedef_serit_y = sag_serit_y;
                            obj.manevra_baslangic_x = x_ego;
                            obj.manevra_aktif = true;
                        else
                            obj.aktif_karar = 'SERIT_KORUMA';
                            obj.karar_aciklamasi = 'Serit Koruma ve Seyir Hizi';
                        end
                    else
                        obj.aktif_karar = 'SERIT_KORUMA';
                        obj.karar_aciklamasi = 'Serit Koruma ve Seyir Hizi';
                    end
                end
            end

            % 4. Ortak Waypoint Uretimi (Dinamik Yörünge Harmanlama)
            % Benchmark senaryolarinda baz referans yolu muhafaza edilir.
            % Dinamik yol uretimi aktiflestirildiginde ise 5. derece polinom ile yol kaydirilir.
            guncel_referans_yol = baz_referans_yol;

            if obj.dinamik_waypoint_uret_aktif && obj.manevra_aktif && abs(obj.hedef_serit_y - mevcut_serit_y) > 0.5
                X = baz_referans_yol(:, 1);
                Y = baz_referans_yol(:, 2);
                x_start = obj.manevra_baslangic_x;
                x_end   = x_start + obj.MANEVRA_UZUNLUGU;
                y_start = mevcut_serit_y;
                y_target= obj.hedef_serit_y;

                for i = 1:length(X)
                    xi = X(i);
                    if xi >= x_start && xi <= x_end
                        s = (xi - x_start) / (x_end - x_start);
                        poly = 10*s^3 - 15*s^4 + 6*s^5; % 5. derece duzgun polinom
                        Y(i) = y_start + (y_target - y_start) * poly;
                    elseif xi > x_end
                        Y(i) = y_target;
                    end
                end

                dx = 0.5;
                if length(X) > 1; dx = X(2) - X(1); end
                dY = gradient(Y, dx);
                d2Y = gradient(dY, dx);
                Psi = atan(dY);
                C = d2Y ./ ((1 + dY.^2).^(1.5));
                R = 1 ./ (abs(C) + 1e-5);
                guncel_referans_yol = [X, Y, Psi, R, C];
            end

            % Karar bilgisi yapisi
            karar_bilgisi = struct();
            karar_bilgisi.karar = obj.aktif_karar;
            karar_bilgisi.aciklama = obj.karar_aciklamasi;
            karar_bilgisi.hedef_hiz = onerilen_hiz;
            karar_bilgisi.hedef_serit_y = obj.hedef_serit_y;
            karar_bilgisi.on_nesne = on_nesne;
            karar_bilgisi.min_dx = min_dx;
            karar_bilgisi.manevra_aktif = obj.manevra_aktif;
        end

        function durum_sifirla(obj)
            % DURUM_SIFIRLA Planlayici durumunu sifirlar.
            obj.aktif_karar         = 'SERIT_KORUMA';
            obj.karar_aciklamasi    = 'Serit Koruma ve Seyir Hizi';
            obj.hedef_serit_y       = 0.0;
            obj.manevra_baslangic_x = 0.0;
            obj.manevra_aktif       = false;
            obj.sollandi_arac_id    = 0;
        end
    end

    methods (Access = private)
        function [on_nesne, min_dx] = ondeki_nesneyi_tara(obj, x_ego, y_ego, engeller, cevre_araclar)
            on_nesne = [];
            min_dx = inf;

            % 1. Statik Engeller
            if ~isempty(engeller)
                for i = 1:length(engeller)
                    eng = engeller(i);
                    dx = eng.x - x_ego;
                    dy = abs(eng.y - y_ego);
                    if dx > 0 && dx < min_dx && dy < (obj.LANE_WIDTH / 2.0)
                        min_dx = dx;
                        on_nesne = struct('x', eng.x, 'y', eng.y, 'v', 0.0, 'ad', eng.ad, 'tur', 'statik');
                    end
                end
            end

            % 2. Dinamik Cevre Araclar
            if ~isempty(cevre_araclar)
                for i = 1:length(cevre_araclar)
                    veh = cevre_araclar(i);
                    dx = veh.x - x_ego;
                    dy = abs(veh.y - y_ego);
                    if dx > 0 && dx < min_dx && dy < (obj.LANE_WIDTH / 2.0)
                        min_dx = dx;
                        on_nesne = struct('x', veh.x, 'y', veh.y, 'v', veh.v, 'ad', sprintf('Trafik %d', i), 'tur', 'arac', 'id', i);
                    end
                end
            end
        end

        function [guvenli, engel] = serit_guvenli_mi(obj, x_ego, hedef_y, cevre_araclar, engeller)
            guvenli = true;
            engel = [];
            koridor_genislik = obj.LANE_WIDTH * 0.45;

            % On ve arka guvenlik marjlari
            on_guvenlik_marji  = 30.0;
            arka_guvenlik_marji = 20.0;

            % 1. Cevre Araclari Kontrol Et
            if ~isempty(cevre_araclar)
                for i = 1:length(cevre_araclar)
                    veh = cevre_araclar(i);
                    dx = veh.x - x_ego;
                    dy = abs(veh.y - hedef_y);
                    if dy < koridor_genislik
                        % Arac hedef seritte
                        if dx >= -arka_guvenlik_marji && dx <= on_guvenlik_marji
                            guvenli = false;
                            engel = veh;
                            return;
                        end
                    end
                end
            end

            % 2. Statik Engelleri Kontrol Et
            if ~isempty(engeller)
                for i = 1:length(engeller)
                    eng = engeller(i);
                    dx = eng.x - x_ego;
                    dy = abs(eng.y - hedef_y);
                    if dy < koridor_genislik
                        if dx >= 0 && dx <= on_guvenlik_marji
                            guvenli = false;
                            engel = eng;
                            return;
                        end
                    end
                end
            end
        end

        function val = alan_oku(~, s, alan_adi, varsayilan)
            if isfield(s, alan_adi) && ~isempty(s.(alan_adi))
                val = s.(alan_adi);
            else
                val = varsayilan;
            end
        end
    end
end

function ctrl = create_controller(current_y, speed_limit, v0)
ctrl.current_lane_y = current_y;
ctrl.target_lane_y  = current_y;
ctrl.speed_limit    = speed_limit;
ctrl.v_d            = v0;
ctrl.fsm_state      = 'ACC';
ctrl.cmd            = 0;
ctrl.last_lc_time   = -10.0; % Ilk anda bekleme suresi engeli olmasin
end

function cmd = decide_lane_command(ego, ctrl, surr_vehicles, t, params)
% Yalnizca ACC durumundayken ve son serit degisiminden en az 2.5 s gectiyse karar ver
cooldown_sec = 2.5;
if ~strcmp(ctrl.fsm_state, 'ACC') || (t - ctrl.last_lc_time) < cooldown_sec
cmd = 0;
return;
end

curr_y          = ctrl.current_lane_y;
if isfield(params, 'LOOKAHEAD_BLOCK')
    lookahead_block = params.LOOKAHEAD_BLOCK;
else
    lookahead_block = 55.0;  % Onde yavas arac algilama mesafesi (m)
end
clear_front     = 75.0;  % Sag seride donmek icin on bosluk (m)
clear_rear      = 30.0;  % Sag seride donmek icin arka bosluk (m)

% Mevcut seritteki en yakin on aracin hizini bul
[curr_front_dx, curr_front_v] = get_lane_lead_info(ego, surr_vehicles, curr_y, params);
blocked_ahead = (curr_front_dx < lookahead_block) && (curr_front_v < ctrl.speed_limit - 1.5);

if blocked_ahead
    % Sol serit varsa ve mevcut seritten gercekten daha hizli/aciksa sola gec (L)
    if curr_y < params.LANE_WIDTH - 0.1
        left_y = curr_y + params.LANE_WIDTH;
        [left_dx, left_v] = get_lane_lead_info(ego, surr_vehicles, left_y, params);
        if left_dx > lookahead_block || left_v > (curr_front_v + 2.0)
            cmd = 1;
            return;
        end
    end

    % Sola gecemiyorsak, sag serit mevcut seritten belirgin sekilde daha hizliysa saga gec (R)
    if curr_y > -params.LANE_WIDTH + 0.1
        right_y = curr_y - params.LANE_WIDTH;
        [right_dx, right_v] = get_lane_lead_info(ego, surr_vehicles, right_y, params);
        if right_dx > lookahead_block || right_v > (curr_front_v + 2.0)
            cmd = -1;
            return;
        end
    end
    cmd = 0;

elseif curr_y > 0.1
    % En sol seritteyiz (y = +3.0) ve onumuz acik -> Orta serit tamamen musaitse saga don (R)
    right_y     = curr_y - params.LANE_WIDTH;
    right_clear = true;
    for i = 1:length(surr_vehicles)
        v = surr_vehicles(i);
        if abs(v.y - right_y) < params.LANE_WIDTH / 2
            dx = v.x - ego.x;
            if (dx >= 0 && dx < clear_front) || (dx < 0 && -dx < clear_rear)
                right_clear = false;
                break;
            end
        end
    end

    if right_clear
        cmd = -1;
    else
        cmd = 0;
    end
else
    cmd = 0;
end


end

function [min_dx, lead_v] = get_lane_lead_info(ego, surr_vehicles, lane_y, params)
min_dx = inf;
lead_v = inf;
for i = 1:length(surr_vehicles)
v = surr_vehicles(i);
if abs(v.y - lane_y) < params.LANE_WIDTH / 2
dx = v.x - ego.x;
if dx > 0 && dx < min_dx
min_dx = dx;
lead_v = v.v;
end
end
end
end

function ref = create_ref_filter(y0)
% 2. dereceden referans filtresi baslangic durumlari
ref.y   = y0;
ref.dy  = 0.0;
ref.ddy = 0.0;
end

function ref = update_ref_filter(ref, target_y, dt, params)
% Kritik sonumlu 2. dereceden filtre: ddy + 2zetawdy + w^2(y - target_y) = 0
w = params.REF_OMEGA;
z = params.REF_ZETA;

ref.ddy = (w^2) * (target_y - ref.y) - 2 * z * w * ref.dy;
ref.dy  = ref.dy + ref.ddy * dt;
ref.y   = ref.y  + ref.dy  * dt;


end
