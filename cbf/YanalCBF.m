classdef YanalCBF < handle
    % YANALCBF Otonom araclar icin CBF-CLF-QP tabanli Yanal ve Boylamasina Kontrolcu.
    %
    % mkm_cbf_deneme projesindeki CLF (Kontrol Lyapunov Fonksiyonu) ve 
    % CBF (Kontrol Bariyer Fonksiyonu) kuadratik programlama algoritmasini
    % moduler bir nesne arayuzu olarak sunar.
    %
    % MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    properties
        % Fiziksel Parametreler
        LF
        LR
        L_FC
        L_RC
        W_LC
        W_RC
        M
        IZ
        CAF
        CAR
        A_L
        BETA_MAX
        LANE_WIDTH

        % CLF / CBF Agirliklari
        ALPHA_V
        ALPHA_Y
        ALPHA_PSI
        GAMMA_FC
        GAMMA_FT
        GAMMA_BT
        P_V
        P_Y
        P_PSI
        EPSILON

        % Dahili Durum
        fsm_state
        current_lane_y
        target_lane_y
        v_d
        speed_limit
        onceki_direksiyon
        cozucu_ayarlari
    end

    methods
        function obj = YanalCBF(parametreler)
            if nargin < 1 || isempty(parametreler)
                parametreler = struct();
            end

            obj.LF = obj.alan_oku(parametreler, 'LF', 1.11);
            obj.LR = obj.alan_oku(parametreler, 'LR', 1.74);
            obj.L_FC = obj.alan_oku(parametreler, 'L_FC', 2.15);
            obj.L_RC = obj.alan_oku(parametreler, 'L_RC', 2.77);
            obj.W_LC = obj.alan_oku(parametreler, 'W_LC', 0.93);
            obj.W_RC = obj.alan_oku(parametreler, 'W_RC', 0.93);

            obj.M   = obj.alan_oku(parametreler, 'M', 1650);
            obj.IZ  = obj.alan_oku(parametreler, 'IZ', 3234);
            obj.CAF = obj.alan_oku(parametreler, 'CAF', 150000);
            obj.CAR = obj.alan_oku(parametreler, 'CAR', 150000);

            obj.A_L = obj.alan_oku(parametreler, 'A_L', 0.3 * 9.81);
            obj.BETA_MAX = obj.alan_oku(parametreler, 'BETA_MAX', 15 * pi / 180);
            obj.LANE_WIDTH = obj.alan_oku(parametreler, 'LANE_WIDTH', 3.5);
            obj.EPSILON = obj.alan_oku(parametreler, 'EPSILON', 0.5);

            % CLF / CBF Parametreleri
            obj.ALPHA_V = obj.alan_oku(parametreler, 'ALPHA_V', 1.7);
            obj.ALPHA_Y = obj.alan_oku(parametreler, 'ALPHA_Y', 0.8);
            obj.ALPHA_PSI = obj.alan_oku(parametreler, 'ALPHA_PSI', 12.0);
            obj.GAMMA_FC = obj.alan_oku(parametreler, 'GAMMA_FC', 1.0);
            obj.GAMMA_FT = obj.alan_oku(parametreler, 'GAMMA_FT', 1.0);
            obj.GAMMA_BT = obj.alan_oku(parametreler, 'GAMMA_BT', 1.0);

            obj.P_V = obj.alan_oku(parametreler, 'P_V', 0.1);
            obj.P_Y = obj.alan_oku(parametreler, 'P_Y', 15.0);
            obj.P_PSI = obj.alan_oku(parametreler, 'P_PSI', 400.0);

            obj.fsm_state = 'ACC';
            obj.current_lane_y = 0.0;
            obj.target_lane_y = 0.0;
            obj.v_d = 20.0;
            obj.speed_limit = 22.0;
            obj.onceki_direksiyon = 0.0;

            obj.cozucu_ayarlari = optimoptions('quadprog', 'Display', 'off');
        end

        function [delta, ek_bilgi] = kontrol_hesapla(obj, ego, referans_yol, boylamasina_hiz, cevre_araclar)
            t_baslangic = tic;

            if nargin < 4 || isempty(boylamasina_hiz)
                boylamasina_hiz = ego.v;
            end
            if nargin < 5
                cevre_araclar = [];
            end

            % Hedef y belirleme
            if isscalar(referans_yol)
                hedef_y = referans_yol;
                psi_ref = 0.0;
            elseif size(referans_yol, 2) >= 2
                % En yakin yol noktasi
                dx = referans_yol(:, 1) - ego.x;
                dy = referans_yol(:, 2) - ego.y;
                [~, idx] = min(dx.^2 + dy.^2);
                hedef_y = referans_yol(idx, 2);
                psi_ref = referans_yol(idx, 3);
            else
                hedef_y = 0.0;
                psi_ref = 0.0;
            end

            obj.target_lane_y = hedef_y;
            obj.v_d = boylamasina_hiz;

            % On arac ve engelleri tespit et
            fc = [];
            min_dx = inf;
            if ~isempty(cevre_araclar)
                for i = 1:length(cevre_araclar)
                    veh = cevre_araclar(i);
                    if abs(veh.y - ego.y) < obj.LANE_WIDTH / 2
                        if veh.x > ego.x && (veh.x - ego.x) < min_dx
                            min_dx = veh.x - ego.x;
                            fc = veh;
                        end
                    end
                end
            end

            % QP Formülasyonu
            % z = [a, beta, d1, d2, d3]'
            H = diag([1.0, 10.0, 2*obj.P_V, 2*obj.P_Y, 2*obj.P_PSI]);
            f = zeros(5, 1);

            v = ego.v;
            psi = ego.psi;
            y = ego.y;

            A_list = [];
            b_list = [];

            % --- CLF Kısıtları ---
            % 1. Hız CLF: (v - vd)^2
            A_list = [A_list; 2*(v - obj.v_d), 0, -1, 0, 0];
            b_list = [b_list; -obj.ALPHA_V * (v - obj.v_d)^2];

            % 2. Yanal Pozisyon CLF: (y - y_l)^2
            A_list = [A_list; 0, 2*(y - hedef_y)*v*cos(psi), 0, -1, 0];
            b_list = [b_list; -obj.ALPHA_Y * (y - hedef_y)^2 - 2*(y - hedef_y)*v*sin(psi)];

            % 3. Yönelme Açısı CLF: (psi - psi_ref)^2
            e_psi = aci_normallestir(psi - psi_ref);
            A_list = [A_list; 0, 2*e_psi*(v / obj.LR), 0, 0, -1];
            b_list = [b_list; -obj.ALPHA_PSI * e_psi^2];

            % --- CBF Kısıtı (Ön araç varsa) ---
            D_min = obj.L_FC + obj.L_RC;
            if ~isempty(fc)
                dx_fc = fc.x - ego.x - D_min;
                veh_v = 0;
                veh_a = 0;
                if isfield(fc, 'v'); veh_v = fc.v; end
                if isfield(fc, 'a'); veh_a = fc.a; end

                if v >= veh_v
                    h_fc = dx_fc - (1 + obj.EPSILON)*v - ((veh_v - v)^2) / (2 * obj.A_L);
                    L_f_h = veh_v - v*cos(psi) - ((veh_v - v)/obj.A_L) * veh_a;
                    L_g_h_a = ((veh_v - v)/obj.A_L) - (1 + obj.EPSILON);
                else
                    h_fc = dx_fc - (1 + obj.EPSILON)*v;
                    L_f_h = veh_v - v*cos(psi);
                    L_g_h_a = -(1 + obj.EPSILON);
                end
                A_list = [A_list; -L_g_h_a, 0, 0, 0, 0];
                b_list = [b_list; obj.GAMMA_FC * h_fc + L_f_h];
            end

            lb = [-obj.A_L; -obj.BETA_MAX; -inf; -inf; -inf];
            ub = [ obj.A_L;  obj.BETA_MAX;  inf;  inf;  inf];

            [z, ~, exitflag] = quadprog(H, f, A_list, b_list, [], [], lb, ub, zeros(5,1), obj.cozucu_ayarlari);

            if exitflag > 0 && ~isempty(z)
                a_opt = z(1);
                beta_opt = z(2);
                basarili = true;
            else
                a_opt = -obj.A_L;
                beta_opt = 0.0;
                basarili = false;
            end

            % Kinematik beta acisini dinamik on tekerlek direksiyon acisina (delta) esle
            delta = beta_opt * (obj.LF + obj.LR) / obj.LR;

            % Sinirla
            delta = max(min(delta, 25*pi/180), -25*pi/180);
            obj.onceki_direksiyon = delta;
            t_gecen = toc(t_baslangic);

            ek_bilgi = struct();
            ek_bilgi.a_opt = a_opt;
            ek_bilgi.beta_opt = beta_opt;
            ek_bilgi.delta = delta;
            ek_bilgi.yanal_hata = y - hedef_y;
            ek_bilgi.yonelme_hatasi = psi - psi_ref;
            ek_bilgi.hesaplama_suresi = t_gecen;
            ek_bilgi.basarili = basarili;
        end

        function durum_sifirla(obj)
            obj.fsm_state = 'ACC';
            obj.onceki_direksiyon = 0.0;
        end
    end

    methods (Access = private)
        function val = alan_oku(~, s, field, default_val)
            if isfield(s, field) && ~isempty(s.(field))
                val = s.(field);
            else
                val = default_val;
            end
        end
    end
end
