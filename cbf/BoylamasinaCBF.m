classdef BoylamasinaCBF < handle
    % BOYLAMASINACBF Otonom araclar icin CBF-CLF-QP tabanli Boylamasina Hiz ve Guvenlik Kontrolcusu.
    %
    % Bu sinif:
    %   1. Hız Takibi (CLF - Control Lyapunov Function):
    %      V(v) = (v - v_des)^2 fonksiyonu ile hedef seyir hizina asimptotik yakinsama saglar.
    %   2. Guvenli Takip Mesafesi ve Kaza Onleme (CBF - Control Barrier Function):
    %      Onundeki statik engel ve hareketli cevre araclara karsi zaman basligi (time headway)
    %      ve durma mesafesi bariyeri h(x) >= 0 sartini kuadratik programlama (QP) ile kesin garanti eder.
    %
    % Yanal MPC kontrolcusu ile birlikte calistiginda tam otonom "Longitudinal CBF + Lateral MPC"
    % mimarisini olusturur.
    %
    % MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    properties
        % Fiziksel Parametreler
        A_L             % Maksimum nominal boylamasina ivme/frenleme [m/s^2] (0.3g)
        A_L_ACIL        % Acil durum maksimum frenleme siniri [m/s^2] (0.6g)
        L_FC            % Agirlik merkezinden on tampona mesafe [m]
        L_RC            % Agirlik merkezinden arka tampona mesafe [m]
        LANE_WIDTH      % Serit genisligi [m]

        % CLF / CBF Parametreleri
        ALPHA_V         % Hiz hatasi sonumleme katsayisi (CLF decay rate)
        GAMMA_FC        % On takip bariyeri katsayisi (CBF class-K gain)
        EPSILON         % Zaman basligi marji (Time headway margin, saniye)
        P_V             % Hiz CLF gevseme (slack) degiskeni agirligi

        % Dahili Cozucu
        cozucu_ayarlari
        onceki_ivme
    end

    methods
        function obj = BoylamasinaCBF(parametreler)
            if nargin < 1 || isempty(parametreler)
                parametreler = struct();
            end

            obj.A_L        = obj.alan_oku(parametreler, 'A_L', 0.3 * 9.81);
            obj.A_L_ACIL   = obj.alan_oku(parametreler, 'A_L_ACIL', 0.6 * 9.81);
            obj.L_FC       = obj.alan_oku(parametreler, 'L_FC', 2.15);
            obj.L_RC       = obj.alan_oku(parametreler, 'L_RC', 2.77);
            obj.LANE_WIDTH = obj.alan_oku(parametreler, 'LANE_WIDTH', 3.5);

            % CLF / CBF Parametreleri (mkm_cbf_deneme ile optimize uyumlu)
            obj.ALPHA_V  = obj.alan_oku(parametreler, 'ALPHA_V', 1.7);
            obj.GAMMA_FC = obj.alan_oku(parametreler, 'GAMMA_FC', 1.2);
            obj.EPSILON  = obj.alan_oku(parametreler, 'EPSILON', 0.5);
            obj.P_V      = obj.alan_oku(parametreler, 'P_V', 0.1);

            obj.onceki_ivme = 0.0;
            obj.cozucu_ayarlari = optimoptions('quadprog', ...
                'Display', 'off', ...
                'Algorithm', 'interior-point-convex');
        end

        function [a_opt, ek_bilgi] = kontrol_hesapla(obj, ego, hedef_hiz, engeller, cevre_araclar)
            % KONTROL_HESAPLA Ego durumu ve engelleri alarak CBF-CLF-QP ile guvenli ivmeyi (a_opt) cozer.
            t_baslangic = tic;

            if nargin < 4; engeller = []; end
            if nargin < 5; cevre_araclar = []; end

            v_ego = ego.vx;
            psi_ego = ego.psi;
            v_hedef = hedef_hiz;

            % 1. En yakin ondeki engeli / araci tespit et (Koridor Filtresi)
            [fc, mesafe_fc] = obj.ondeki_en_yakin_nesneyi_bul(ego, engeller, cevre_araclar);

            % 2. QP Problemini Kur: Karar degiskeni z = [a; delta_slack]
            %    Maliyet: J = 0.5 * a^2 + 0.5 * P_v * delta_slack^2
            H = diag([1.0, 2.0 * obj.P_V]);
            f = zeros(2, 1);

            A_list = [];
            b_list = [];

            % --- CLF KISITI: Hiz Takibi (v - v_hedef)^2 ---
            % 2 * (v - v_d) * a - delta_slack <= -ALPHA_V * (v - v_d)^2
            A_list = [A_list; 2 * (v_ego - v_hedef), -1.0];
            b_list = [b_list; -obj.ALPHA_V * (v_ego - v_hedef)^2];

            % --- CBF KISITI: On Engel / Arac Guvenlik Bariyeri ---
            bariyer_aktif = false;
            h_degeri = Inf;
            if ~isempty(fc)
                bariyer_aktif = true;
                D_min = obj.L_FC + obj.L_RC + 2.0; % Guvenli durma mesafesi [m]
                dx_fc = max(fc.x - ego.x - D_min, 0.1);
                v_fc = fc.v;
                a_fc = 0.0;
                if isfield(fc, 'a'); a_fc = fc.a; end

                if v_ego >= v_fc
                    h_fc = dx_fc - (1.0 + obj.EPSILON) * v_ego - ((v_fc - v_ego)^2) / (2 * obj.A_L);
                    L_f_h = v_fc - v_ego * cos(psi_ego) - ((v_fc - v_ego) / obj.A_L) * a_fc;
                    L_g_h_a = ((v_fc - v_ego) / obj.A_L) - (1.0 + obj.EPSILON);
                else
                    h_fc = dx_fc - (1.0 + obj.EPSILON) * v_ego;
                    L_f_h = v_fc - v_ego * cos(psi_ego);
                    L_g_h_a = -(1.0 + obj.EPSILON);
                end

                % CBF sart: L_f_h + L_g_h * a + GAMMA * h >= 0
                % => -L_g_h * a <= GAMMA * h + L_f_h
                A_list = [A_list; -L_g_h_a, 0.0];
                b_list = [b_list; obj.GAMMA_FC * h_fc + L_f_h];
                h_degeri = h_fc;
            end

            % 3. Eyleyici Limitleri: [-A_L, +A_L]
            lb = [-obj.A_L; -inf];
            ub = [ obj.A_L;  inf];

            % 4. QP Cozumu
            [z, ~, exitflag] = quadprog(H, f, A_list, b_list, [], [], lb, ub, [obj.onceki_ivme; 0], obj.cozucu_ayarlari);

            if exitflag > 0 && ~isempty(z)
                a_opt = z(1);
                slack = z(2);
                basarili = true;
            else
                % Cozum bulunamazsa emniyetli frenleme (Fail-Safe Braking)
                a_opt = -obj.A_L_ACIL;
                slack = 0.0;
                basarili = false;
            end

            % Acil durum guvenlik sinirlayicisi (TTC < 1.5s ise sert fren)
            if ~isempty(fc) && (fc.x - ego.x) < 15.0 && v_ego > fc.v
                a_opt = min(a_opt, -obj.A_L_ACIL);
            end

            obj.onceki_ivme = a_opt;
            t_hesaplama = toc(t_baslangic);

            ek_bilgi = struct();
            ek_bilgi.a_opt = a_opt;
            ek_bilgi.slack = slack;
            ek_bilgi.basarili = basarili;
            ek_bilgi.bariyer_aktif = bariyer_aktif;
            ek_bilgi.h_bariyer = h_degeri;
            ek_bilgi.on_engel = fc;
            ek_bilgi.on_mesafe = mesafe_fc;
            ek_bilgi.hesaplama_suresi = t_hesaplama;
        end

        function durum_sifirla(obj)
            obj.onceki_ivme = 0.0;
        end
    end

    methods (Access = private)
        function [fc, min_dx] = ondeki_en_yakin_nesneyi_bul(obj, ego, engeller, cevre_araclar)
            fc = [];
            min_dx = inf;

            % 1. Statik engeller: Yanal kacinma yapilamayan kritik son tampon mesafesinde fail-safe
            if ~isempty(engeller)
                for i = 1:length(engeller)
                    eng = engeller(i);
                    dx = eng.x - ego.x;
                    dy = abs(eng.y - ego.y);
                    % Arac ayni serit eksenindeyse ve yanal kacinma yoksa son 25 metrede frenler
                    if dx > 0 && dx < 25.0 && dy < (obj.LANE_WIDTH / 3.0) && dx < min_dx
                        min_dx = dx;
                        fc = struct('x', eng.x, 'y', eng.y, 'v', 0.0, 'a', 0.0, 'ad', eng.ad);
                    end
                end
            end

            % 2. Dinamik cevre araclar: Otoyol ondeki arac takip koridoru (Time-headway CBF)
            if ~isempty(cevre_araclar)
                for i = 1:length(cevre_araclar)
                    veh = cevre_araclar(i);
                    dx = veh.x - ego.x;
                    dy = abs(veh.y - ego.y);
                    if dx > 0 && dx < min_dx && dy < (obj.LANE_WIDTH / 2.0)
                        min_dx = dx;
                        fc = struct('x', veh.x, 'y', veh.y, 'v', veh.v, 'a', 0.0, 'ad', sprintf('Trafik Arac %d', i));
                    end
                end
            end
        end

        function val = alan_oku(~, s, alan_adi, varsayilan)
            if (isstruct(s) && isfield(s, alan_adi) && ~isempty(s.(alan_adi))) || ...
               (isobject(s) && isprop(s, alan_adi) && ~isempty(s.(alan_adi)))
                val = s.(alan_adi);
            else
                val = varsayilan;
            end
        end
    end
end
