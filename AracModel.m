classdef AracModel < handle
    % ARACMODEL Otonom araclar icin tum kontrolculer (MPC, CBF, LQR, NDI, SMC)
    % tarafindan ortak kullanilan, dogrusal olmayan dinamik bisiklet modeli sinifi.
    %
    % Bu sinif:
    %   1. Aracın tüm fiziksel, geometrik ve lastik parametrelerini tek bir merkezde tutar.
    %   2. Durum degiskenlerini (x, y, psi, vx, vy, r, delta, ax, ay) barindirir ve
    %      adim_ilerlet() metodu ile dinamik bisiklet modeli plant simulasyonunu yurutur.
    %   3. kontrolculerin (MPC, LQR, CBF, NDI, SMC) ortak ihtiyaci olan dogrusallastirilmis
    %      ve ayriklastirilmis durum-uzay matrislerini (A, B, C, D, Ad, Bd) dinamik olarak uretir.
    %   4. Tum kontrol ve telemetri gecmisini kaydeder.
    %
    % MKM 505E - Gelismis Mekatronik Kontrol Yontemleri (Donem Projesi)

    properties
        rk4_alt_adim
        % =================================================================
        % 1. ARAC VE GEOMETRI PARAMETRELERI
        % =================================================================
        M                   % Arac toplam kutlesi [kg] (varsayilan: 1650)
        IZ                  % Dusey eksen eylemsizlik momenti [kg*m^2] (varsayilan: 3234)
        LF                  % Agirlik merkezinden on dingile mesafe [m] (varsayilan: 1.11)
        LR                  % Agirlik merkezinden arka dingile mesafe [m] (varsayilan: 1.74)
        L                   % Toplam dingil mesafesi [m] (LF + LR = 2.85)
        L_FC                % Agirlik merkezinden on tampona mesafe [m] (varsayilan: 2.15)
        L_RC                % Agirlik merkezinden arka tampona mesafe [m] (varsayilan: 2.77)
        W_LC                % Agirlik merkezinden sol kenara mesafe [m] (varsayilan: 0.93)
        W_RC                % Agirlik merkezinden sag kenara mesafe [m] (varsayilan: 0.93)
        GENISLIK            % Toplam arac genisligi [m] (W_LC + W_RC = 1.86)
        UZUNLUK             % Toplam arac uzunlugu [m] (L_FC + L_RC = 4.92)
        LANE_WIDTH          % Standart serit genisligi [m] (varsayilan: 3.5)

        % Lastik Viraj Rijitlikleri (Cornering Stiffness)
        CAF                 % On lastik viraj rijitligi [N/rad] (varsayilan: 150000)
        CAR                 % Arka lastik viraj rijitligi [N/rad] (varsayilan: 150000)

        % =================================================================
        % 2. EYLEMICI VE FIZIKSEL LIMITLER
        % =================================================================
        maks_direksiyon_acisi % Maksimum direksiyon on tekerlek acisi [rad] (25 deg)
        min_direksiyon_acisi  % Minimum direksiyon on tekerlek acisi [rad] (-25 deg)
        maks_direksiyon_hizi  % Maksimum direksiyon donus hizi [rad/s] (40 deg/s)
        A_L                   % Nominal maksimum boylamasina ivme [m/s^2] (0.3g = 2.94 m/s^2)
        A_L_ACIL              % Acil durum maksimum fren ivmesi [m/s^2] (0.6g = 5.88 m/s^2)

        % =================================================================
        % 3. ANLIK ARAC DURUMU (STATE VARIABLES)
        % =================================================================
        x                   % Global X konumu [m]
        y                   % Global Y konumu [m]
        psi                 % Govde yonelim (yaw) acisi [rad]
        vx                  % Govde boylamasina hizi [m/s]
        vy                  % Govde yanal hizi [m/s]
        r                   % Govde donme (yaw rate) acisal hizi [rad/s]
        v                   % Toplam bilezke hiz sqrt(vx^2 + vy^2) [m/s]
        delta               % Anlik on tekerlek acisi [rad]
        ax                  % Anlik boylamasina ivme [m/s^2]
        ay                  % Anlik yanal ivme [m/s^2]

        % =================================================================
        % 4. TELEMETRI VE GECMIS VERILERI
        % =================================================================
        hist_t              % Zaman serisi [s]
        hist_x              % X konumu serisi [m]
        hist_y              % Y konumu serisi [m]
        hist_psi            % Yaw acisi serisi [rad]
        hist_vx             % Vx serisi [m/s]
        hist_vy             % Vy serisi [m/s]
        hist_r              % Yaw rate serisi [rad/s]
        hist_v              % Toplam hiz serisi [m/s]
        hist_delta          % Direksiyon serisi [rad]
        hist_ax             % Boylamasina ivme serisi [m/s^2]
        hist_ay             % Yanal ivme serisi [m/s^2]
        hist_ey             % Yanal takip hatasi serisi [m]
        hist_ev             % Boylamasina hiz hatasi serisi [m/s]
        hist_risk           % Risk puani serisi (0-100)
    end

    methods
        function obj = AracModel(parametreler)
            % ARACMODEL Yapici metot. Parametre struct'i opsiyoneldir.
            if nargin < 1 || isempty(parametreler)
                parametreler = struct();
            end

            obj.rk4_alt_adim = obj.alan_oku(parametreler, 'rk4_alt_adim', 0);
            % Geometri ve kutle
            obj.M       = obj.alan_oku(parametreler, 'M', 1650.0);
            obj.IZ      = obj.alan_oku(parametreler, 'IZ', 3234.0);
            obj.LF      = obj.alan_oku(parametreler, 'LF', 1.11);
            obj.LR      = obj.alan_oku(parametreler, 'LR', 1.74);
            obj.L       = obj.LF + obj.LR;
            obj.L_FC    = obj.alan_oku(parametreler, 'L_FC', 2.15);
            obj.L_RC    = obj.alan_oku(parametreler, 'L_RC', 2.77);
            obj.W_LC    = obj.alan_oku(parametreler, 'W_LC', 0.93);
            obj.W_RC    = obj.alan_oku(parametreler, 'W_RC', 0.93);
            obj.GENISLIK = obj.W_LC + obj.W_RC;
            obj.UZUNLUK  = obj.L_FC + obj.L_RC;
            obj.LANE_WIDTH = obj.alan_oku(parametreler, 'LANE_WIDTH', 3.5);

            % Lastik rijitlikleri
            obj.CAF     = obj.alan_oku(parametreler, 'CAF', 150000.0);
            obj.CAR     = obj.alan_oku(parametreler, 'CAR', 150000.0);

            % Eyleyici limitleri
            deg2rad = pi / 180;
            obj.maks_direksiyon_acisi = obj.alan_oku(parametreler, 'maks_direksiyon_acisi', 25 * deg2rad);
            obj.min_direksiyon_acisi  = obj.alan_oku(parametreler, 'min_direksiyon_acisi', -25 * deg2rad);
            obj.maks_direksiyon_hizi  = obj.alan_oku(parametreler, 'maks_direksiyon_hizi', 40 * deg2rad);
            obj.A_L      = obj.alan_oku(parametreler, 'A_L', 0.3 * 9.81);
            obj.A_L_ACIL = obj.alan_oku(parametreler, 'A_L_ACIL', 0.6 * 9.81);

            % Durumu baslat
            obj.durum_ayarla(0.0, 0.0, 0.0, 15.0);
            obj.gecmis_temizle();
        end

        function durum_ayarla(obj, x0, y0, psi0, vx0, vy0, r0)
            % DURUM_AYARLA Aracin baslangic durumunu kurar.
            if nargin < 5; vx0 = 15.0; end
            if nargin < 6; vy0 = 0.0; end
            if nargin < 7; r0 = 0.0; end

            obj.x     = x0;
            obj.y     = y0;
            obj.psi   = psi0;
            obj.vx    = max(vx0, 0.1);
            obj.vy    = vy0;
            obj.r     = r0;
            obj.v     = sqrt(obj.vx^2 + obj.vy^2);
            obj.delta = 0.0;
            obj.ax    = 0.0;
            obj.ay    = 0.0;
        end

        function gecmis_temizle(obj, adim_tahsis)
            % GECMIS_TEMIZLE Telemetri dizilerini sifirlar ve on-tahsis yapar.
            if nargin < 2 || isempty(adim_tahsis)
                adim_tahsis = 0;
            end
            if adim_tahsis > 0
                obj.hist_t     = zeros(adim_tahsis, 1);
                obj.hist_x     = zeros(adim_tahsis, 1);
                obj.hist_y     = zeros(adim_tahsis, 1);
                obj.hist_psi   = zeros(adim_tahsis, 1);
                obj.hist_vx    = zeros(adim_tahsis, 1);
                obj.hist_vy    = zeros(adim_tahsis, 1);
                obj.hist_r     = zeros(adim_tahsis, 1);
                obj.hist_v     = zeros(adim_tahsis, 1);
                obj.hist_delta = zeros(adim_tahsis, 1);
                obj.hist_ax    = zeros(adim_tahsis, 1);
                obj.hist_ay    = zeros(adim_tahsis, 1);
                obj.hist_ey    = zeros(adim_tahsis, 1);
                obj.hist_ev    = zeros(adim_tahsis, 1);
                obj.hist_risk  = zeros(adim_tahsis, 1);
            else
                obj.hist_t     = [];
                obj.hist_x     = [];
                obj.hist_y     = [];
                obj.hist_psi   = [];
                obj.hist_vx    = [];
                obj.hist_vy    = [];
                obj.hist_r     = [];
                obj.hist_v     = [];
                obj.hist_delta = [];
                obj.hist_ax    = [];
                obj.hist_ay    = [];
                obj.hist_ey    = [];
                obj.hist_ev    = [];
                obj.hist_risk  = [];
            end
        end

        function [ay_anlik, dvx, dvy, dr] = adim_ilerlet(obj, delta_talep, ax_talep, dt, ey, ev, risk, adim_idx)
            % ADIM_ILERLET Eyleyici dinamigini ve dogrusal olmayan dinamik bisiklet modelini
            % birlestirerek araci bir dt adimi ileri simule eder.
            %
            % Girdiler:
            %   delta_talep : Kontrolcuden gelen hedef on tekerlek acisi [rad]
            %   ax_talep    : Kontrolcuden gelen hedef boylamasina ivme [m/s^2]
            %   dt          : Simulasyon adim zamani [s]
            %   ey, ev, risk: Opsiyonel telemetri kayit metrikleri
            %   adim_idx    : Opsiyonel pre-allocated dizi indeksi

            if nargin < 5; ey = 0.0; end
            if nargin < 6; ev = 0.0; end
            if nargin < 7; risk = 0.0; end

            % 1. Eyleyici Dinamikleri ve Doyum Kısıtları (Slew rate & Limits)
            delta_talep = max(min(delta_talep, obj.maks_direksiyon_acisi), obj.min_direksiyon_acisi);
            maks_adim_acisi = obj.maks_direksiyon_hizi * dt;
            delta_farki = delta_talep - obj.delta;
            if obj.rk4_alt_adim > 0
                obj.delta = obj.delta + max(-maks_adim_acisi, min(maks_adim_acisi, delta_farki));
            elseif abs(delta_farki) > (maks_adim_acisi + 1e-4)
                obj.delta = obj.delta + sign(delta_farki) * maks_adim_acisi;
            else
                obj.delta = delta_talep;
            end

            % Boylamasina ivme doyumu
            obj.ax = max(min(ax_talep, obj.A_L), -obj.A_L_ACIL);

            % 2. Dinamik Bisiklet Modeli (Nonlinear Dynamic Bicycle Model)
            vx_guvenli = max(obj.vx, 0.5); % Sifira bolme onleme

            % On ve arka lastik kayma acilari (Slip Angles)
            alpha_f = obj.delta - atan((obj.vy + obj.LF * obj.r) / vx_guvenli);
            alpha_r = -atan((obj.vy - obj.LR * obj.r) / vx_guvenli);

            % Yanal lastik kuvvetleri (Linear tire force region)
            Fyf = obj.CAF * alpha_f;
            Fyr = obj.CAR * alpha_r;

            % Govde ivmeleri
            ay_anlik = (Fyf * cos(obj.delta) + Fyr) / obj.M;
            obj.ay = ay_anlik;

            dvx = obj.ax + obj.r * obj.vy;
            dvy = ay_anlik - obj.r * obj.vx;
            dr  = (obj.LF * Fyf * cos(obj.delta) - obj.LR * Fyr) / obj.IZ;

            % Global kinematik
            dx   = obj.vx * cos(obj.psi) - obj.vy * sin(obj.psi);
            dy   = obj.vx * sin(obj.psi) + obj.vy * cos(obj.psi);
            dpsi = obj.r;

            if obj.rk4_alt_adim > 0
                dt_sub = dt / obj.rk4_alt_adim;
                state  = [obj.x; obj.y; obj.psi; obj.vx; obj.vy; obj.r];

                for k = 1:obj.rk4_alt_adim
                    k1 = vehicle_dynamics(state,                     obj.ax, obj.delta, obj);
                    k2 = vehicle_dynamics(state + 0.5 * dt_sub * k1, obj.ax, obj.delta, obj);
                    k3 = vehicle_dynamics(state + 0.5 * dt_sub * k2, obj.ax, obj.delta, obj);
                    k4 = vehicle_dynamics(state +       dt_sub * k3, obj.ax, obj.delta, obj);

                    state    = state + (dt_sub / 6.0) * (k1 + 2*k2 + 2*k3 + k4);
                    state(4) = max(state(4), 0.0); % Geri gitmeyi engelle (vx >= 0)
                end

                obj.x   = state(1);
                obj.y   = state(2);
                obj.psi = state(3);
                obj.vx  = state(4);
                obj.vy  = state(5);
                obj.r   = state(6);
            else
                % Durum Entegrasyonu (Euler)
                obj.x   = obj.x   + dx   * dt;
                obj.y   = obj.y   + dy   * dt;
                obj.psi = obj.psi + dpsi * dt;
                % Aciyi [-pi, pi] araligina sar
                obj.psi = aci_normallestir(obj.psi);

                obj.vx  = max(obj.vx + dvx * dt, 0.1);
                obj.vy  = obj.vy + dvy * dt;
                obj.r   = obj.r  + dr  * dt;
            end
            obj.v   = sqrt(obj.vx^2 + obj.vy^2);

            % 3. Telemetri Kaydı
            t_sim = 0.0;
            if nargin >= 8 && ~isempty(adim_idx) && adim_idx <= length(obj.hist_t)
                t_sim = (adim_idx - 1) * dt;
                obj.hist_t(adim_idx)     = t_sim;
                obj.hist_x(adim_idx)     = obj.x;
                obj.hist_y(adim_idx)     = obj.y;
                obj.hist_psi(adim_idx)   = obj.psi;
                obj.hist_vx(adim_idx)    = obj.vx;
                obj.hist_vy(adim_idx)    = obj.vy;
                obj.hist_r(adim_idx)     = obj.r;
                obj.hist_v(adim_idx)     = obj.v;
                obj.hist_delta(adim_idx) = obj.delta;
                obj.hist_ax(adim_idx)    = obj.ax;
                obj.hist_ay(adim_idx)    = obj.ay;
                obj.hist_ey(adim_idx)    = ey;
                obj.hist_ev(adim_idx)    = ev;
                obj.hist_risk(adim_idx)  = risk;
            else
                if isempty(obj.hist_t); t_sim = 0.0; else; t_sim = obj.hist_t(end) + dt; end
                obj.hist_t(end+1, 1)     = t_sim;
                obj.hist_x(end+1, 1)     = obj.x;
                obj.hist_y(end+1, 1)     = obj.y;
                obj.hist_psi(end+1, 1)   = obj.psi;
                obj.hist_vx(end+1, 1)    = obj.vx;
                obj.hist_vy(end+1, 1)    = obj.vy;
                obj.hist_r(end+1, 1)     = obj.r;
                obj.hist_v(end+1, 1)     = obj.v;
                obj.hist_delta(end+1, 1) = obj.delta;
                obj.hist_ax(end+1, 1)    = obj.ax;
                obj.hist_ay(end+1, 1)    = obj.ay;
                obj.hist_ey(end+1, 1)    = ey;
                obj.hist_ev(end+1, 1)    = ev;
                obj.hist_risk(end+1, 1)  = risk;
            end
        end

        function [A, B, C, D, Ad, Bd] = durum_uzay_matrisleri_al(obj, vx_calisma, dt)
            % DURUM_UZAY_MATRISLERI_AL Tum yanal kontrolculer (MPC, LQR, CBF, NDI, SMC)
            % icin ortak 4-durumlu lineer hata modeli matrislerini uretir.
            %
            % Durum Vektoru: x = [e_y, e_y_nokta, e_psi, e_psi_nokta]'
            % Kontrol Girisi: u = delta
            %
            % Surekli Form:
            %   dot(x) = A * x + B * u
            % Ayrık Form (Tustin veya Zero-Order-Hold):
            %   x(k+1) = Ad * x(k) + Bd * u(k)

            if nargin < 2 || isempty(vx_calisma)
                vx_calisma = obj.vx;
            end
            if nargin < 3 || isempty(dt)
                dt = 0.05;
            end

            vx = max(vx_calisma, 1.0); % Tekillik onleme
            m  = obj.M;
            Iz = obj.IZ;
            lf = obj.LF;
            lr = obj.LR;
            Cf = obj.CAF;
            Cr = obj.CAR;

            % Surekli Zaman Durum Matrisi A (4 x 4)
            A = zeros(4, 4);
            A(1, 2) = 1.0;
            A(2, 2) = -2 * (Cf + Cr) / (m * vx);
            A(2, 3) =  2 * (Cf + Cr) / m;
            A(2, 4) = -2 * (lf * Cf - lr * Cr) / (m * vx);

            A(3, 4) = 1.0;
            A(4, 2) = -2 * (lf * Cf - lr * Cr) / (Iz * vx);
            A(4, 3) =  2 * (lf * Cf - lr * Cr) / Iz;
            A(4, 4) = -2 * (lf^2 * Cf + lr^2 * Cr) / (Iz * vx);

            % Surekli Zaman Giris Matrisi B (4 x 1)
            B = zeros(4, 1);
            B(2, 1) = 2 * Cf / m;
            B(4, 1) = 2 * lf * Cf / Iz;

            % Cikti ve Gecis Matrisleri
            C = eye(4);
            D = zeros(4, 1);

            % Ayriklastirma: Tustin (Bilinear) Yontemi
            I4 = eye(4);
            Ad = (I4 - 0.5 * dt * A) \ (I4 + 0.5 * dt * A);
            Bd = (I4 - 0.5 * dt * A) \ (B * dt);
        end

        function s = struct_al(obj)
            % STRUCT_AL Gorsellestirme, arayuz ve eski fonksiyonlarla %100 geriye
            % donuk tam uyumluluk icin aracin anlik durumunu struct formatinda dondurur.
            s = struct();
            s.x     = obj.x;
            s.y     = obj.y;
            s.psi   = obj.psi;
            s.vx    = obj.vx;
            s.vy    = obj.vy;
            s.r     = obj.r;
            s.v     = obj.v;
            s.delta = obj.delta;
            s.ax    = obj.ax;
            s.ay    = obj.ay;

            s.hist_t     = obj.hist_t;
            s.hist_x     = obj.hist_x;
            s.hist_y     = obj.hist_y;
            s.hist_psi   = obj.hist_psi;
            s.hist_vx    = obj.hist_vx;
            s.hist_vy    = obj.hist_vy;
            s.hist_r     = obj.hist_r;
            s.hist_v     = obj.hist_v;
            s.hist_delta = obj.hist_delta;
            s.hist_ax    = obj.hist_ax;
            s.hist_ay    = obj.hist_ay;
            s.hist_ey    = obj.hist_ey;
            s.hist_ev    = obj.hist_ev;
            s.hist_risk  = obj.hist_risk;

            % Ayrica gecmis isim uyumlulugu icin hist_time
            s.hist_time = obj.hist_t;
        end

        function p = parametre_struct_al(obj)
            % PARAMETRE_STRUCT_AL Arac parametrelerini struct olarak dondurur.
            p = struct();
            p.M    = obj.M;
            p.IZ   = obj.IZ;
            p.LF   = obj.LF;
            p.LR   = obj.LR;
            p.L_FC = obj.L_FC;
            p.L_RC = obj.L_RC;
            p.W_LC = obj.W_LC;
            p.W_RC = obj.W_RC;
            p.CAF  = obj.CAF;
            p.CAR  = obj.CAR;
            p.A_L  = obj.A_L;
            p.A_L_ACIL = obj.A_L_ACIL;
            p.LANE_WIDTH = obj.LANE_WIDTH;
            p.maks_direksiyon_acisi = obj.maks_direksiyon_acisi;
            p.min_direksiyon_acisi  = obj.min_direksiyon_acisi;
            p.maks_direksiyon_hizi  = obj.maks_direksiyon_hizi;
        end
    end

    methods (Access = private)
        function val = alan_oku(~, s, alan_adi, varsayilan)
            if isfield(s, alan_adi) && ~isempty(s.(alan_adi))
                val = s.(alan_adi);
            else
                val = varsayilan;
            end
        end
    end
end

function dstate = vehicle_dynamics(state, a, delta, params)
% Durum vektoru: state = [x; y; psi; vx; vy; r]
psi = state(3);
vx  = state(4);
vy  = state(5);
r   = state(6);

% Dusuk hizlarda tekilligi onlemek icin guvenli hiz siniri
if vx < 0.5
    alpha_f = 0.0;
    alpha_r = 0.0;
else
    alpha_f = delta - atan((vy + params.LF * r) / vx);
    alpha_r = -atan((vy - params.LR * r) / vx);
end

% Yanal lastik kuvvetleri
Fyf = params.CAF * alpha_f;
Fyr = params.CAR * alpha_r;

% Govde ekseninde dinamik hareket denklemleri
dvx = a + r * vy;
dvy = (Fyf * cos(delta) + Fyr) / params.M - r * vx;
dr  = (params.LF * Fyf * cos(delta) - params.LR * Fyr) / params.IZ;

% Global kinematik donusum
dx   = vx * cos(psi) - vy * sin(psi);
dy   = vx * sin(psi) + vy * cos(psi);
dpsi = r;

dstate = [dx; dy; dpsi; dvx; dvy; dr];


end
