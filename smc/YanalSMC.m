classdef YanalSMC < handle
    % YANALSMC Otonom araclar icin nesne tabanli ve moduler Yanal Kayan Kipli Kontrolcu.
    %
    % Lastik kose donus direngenligi (Calpha) belirsizligine karsi Lyapunov tabanli
    % gurbuzluk saglar. Referans, yol matrisinden Frenet cercevesinde okunur:
    %
    %   Kayan yuzey    : s = e_y_nokta + lambda_1 * e_y + lambda_2 * e_psi
    %   Hata dinamigi  : e_y_ikinokta = f_y + g_y * delta - vx^2 * kappa
    %   Kontrol kurali : delta = (u_hat - K * sat(s / Phi)) / g_hat
    %   Esdeger kontrol: u_hat = vx^2 * kappa - f_hat - lambda_1 * e_y_nokta - lambda_2 * e_psi_nokta
    %
    % Burada vx^2 * kappa terimi, zaman tabanli y_hedef_ikinokta referansinin yol
    % uzerindeki karsiligidir.
    %
    % MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    properties
        % --- ARAC FIZIKSEL PARAMETRELERI ---
        arac_kutlesi            % Toplam arac kutlesi [kg] (m)
        on_dingil_mesafesi      % Agirlik merkezinin on dingile uzakligi [m] (lf)
        arka_dingil_mesafesi    % Agirlik merkezinin arka dingile uzakligi [m] (lr)

        % --- LASTIK BELIRSIZLIK ARALIGI ---
        lastik_rijitligi_min    % Beklenen en dusuk aks direngenligi [N/rad] (islak zemin)
        lastik_rijitligi_maks   % Beklenen en yuksek aks direngenligi [N/rad] (kuru zemin)
        lastik_rijitligi_tasarim % Tasarim degeri: sqrt(min * maks) -> g_hat = sqrt(g_min * g_maks)
        beta_kazanc             % Kazanc belirsizligi: sqrt(maks / min)

        % --- SMC KONTROLCU HIPERPARAMETRELERI ---
        lambda_1                % Yanal hata agirligi [1/s] (yerlesme suresi)
        lambda_2                % Sapma hatasi agirligi [m/(s*rad)] (yaw sonumu)
        K                       % Gurbuzluk kazanci [m/s^2]
        Phi                     % Sinir tabakasi kalinligi [m/s]
        eta                     % Ulasma kosulu payi [m/s^2]
        model_hata_payi         % Modellenmemis dinamikler icin sabit F payi [m/s^2]
        maks_yanal_ivme_talebi  % Egrilik ileri beslemesinin ivme siniri [m/s^2]
        ornekleme_zamani        % Kontrol cevrim suresi [s] (Ts)

        % --- FIZIKSEL VE EYLEYICI KISITLARI ---
        maks_direksiyon_acisi   % Maksimum direksiyon acisi [rad] (delta_maks)
        min_direksiyon_acisi    % Minimum direksiyon acisi [rad] (delta_min)
        maks_direksiyon_hizi    % Maksimum direksiyon acisal degisim hizi [rad/s]

        % --- DAHILI DURUM VE BELLEK ---
        onceki_direksiyon_acisi % Bir onceki kontrol adiminda uygulanan direksiyon [rad]
    end

    methods
        %% =================================================================
        % 1. YAPICI METOT (CONSTRUCTOR)
        % =================================================================
        function obj = YanalSMC(parametreler)
            % YanalSMC sinifini verilen parametre yapisiyla baslatir.
            if nargin < 1 || isempty(parametreler)
                parametreler = struct();
            end

            % Arac parametreleri
            obj.arac_kutlesi         = obj.alan_oku(parametreler, 'arac_kutlesi', 1650.0);
            obj.on_dingil_mesafesi   = obj.alan_oku(parametreler, 'on_dingil_mesafesi', 1.11);
            obj.arka_dingil_mesafesi = obj.alan_oku(parametreler, 'arka_dingil_mesafesi', 1.74);

            % Belirsizlik araligi: gercek zemin bilgisi kontrolcuye verilmez
            obj.lastik_rijitligi_min  = obj.alan_oku(parametreler, 'lastik_rijitligi_min', 70000.0);
            obj.lastik_rijitligi_maks = obj.alan_oku(parametreler, 'lastik_rijitligi_maks', 150000.0);
            obj.lastik_rijitligi_tasarim = sqrt(obj.lastik_rijitligi_min * obj.lastik_rijitligi_maks);
            obj.beta_kazanc = sqrt(obj.lastik_rijitligi_maks / obj.lastik_rijitligi_min);

            % SMC Parametreleri (K / Phi = 13.3'te hiz doyumlu limit cevrimi goruldugu icin 10 secildi)
            obj.lambda_1 = obj.alan_oku(parametreler, 'lambda_1', 3.0);
            obj.lambda_2 = obj.alan_oku(parametreler, 'lambda_2', 5.0);
            obj.K        = obj.alan_oku(parametreler, 'K', 5.0);
            obj.Phi      = obj.alan_oku(parametreler, 'Phi', 0.50);
            obj.eta      = obj.alan_oku(parametreler, 'eta', 0.1);
            obj.model_hata_payi = obj.alan_oku(parametreler, 'model_hata_payi', 0.2);
            obj.maks_yanal_ivme_talebi = obj.alan_oku(parametreler, 'maks_yanal_ivme_talebi', 0.85 * 9.81);
            obj.ornekleme_zamani = obj.alan_oku(parametreler, 'ornekleme_zamani', 0.05);

            % Eyleyici Limitleri
            deg2rad = pi / 180;
            obj.maks_direksiyon_acisi = obj.alan_oku(parametreler, 'maks_direksiyon_acisi', 25 * deg2rad);
            obj.min_direksiyon_acisi  = obj.alan_oku(parametreler, 'min_direksiyon_acisi', -25 * deg2rad);
            obj.maks_direksiyon_hizi  = obj.alan_oku(parametreler, 'maks_direksiyon_hizi', 40 * deg2rad);

            obj.onceki_direksiyon_acisi = 0.0;
        end

        %% =================================================================
        % 2. ANA KONTROL HESAPLAMA METODU
        % =================================================================
        function [direksiyon_komutu, ek_bilgi] = kontrol_hesapla(obj, arac_durumu, referans_yol, ~)
            % KONTROL_HESAPLA Arac durumunu ve referans yolu alarak direksiyon acisini uretir.
            %
            % Girdiler:
            %   arac_durumu  : struct (x, y, psi, vx, vy, r)
            %   referans_yol : [N x 5] yol matrisi ya da skaler hedef serit y_hedef
            %   (ucuncu girdi YanalMPC ile ayni cagri bicimi icindir, kullanilmaz)
            %
            % Ciktilar:
            %   direksiyon_komutu : Eyleyiciye iletilecek on tekerlek acisi [rad]
            %   ek_bilgi          : Detayli tani ve hata bilgisi

            zaman_baslangic = tic;

            vx_guvenli = max(arac_durumu.vx, 0.5); % Sifira bolunmeyi onleyici guvenlik siniri

            % 1. Referans noktayi ve yol egriligini tespit et
            [hedef_nokta, ham_egrilik] = obj.referans_nokta_tespit_et(arac_durumu.x, arac_durumu.y, referans_yol);

            % 2. Yoldaki egrilik sicramalari esdeger kontrole aynen gecmesin
            maks_egrilik = obj.maks_yanal_ivme_talebi / vx_guvenli^2;
            egrilik = doyur(ham_egrilik, -maks_egrilik, maks_egrilik);

            % 3. Hata vektoru: e = [e_y, e_y_nokta, e_psi, e_psi_nokta]'
            hata_vektoru = obj.hata_dinamigi_hesapla(arac_durumu, hedef_nokta, vx_guvenli, egrilik);
            e_y         = hata_vektoru(1);
            e_y_nokta   = hata_vektoru(2);
            e_psi       = hata_vektoru(3);
            e_psi_nokta = hata_vektoru(4);

            % 4. Kayan yuzey
            s = e_y_nokta + obj.lambda_1 * e_y + obj.lambda_2 * e_psi;

            % 5. Anlik hizla nominal model: f_hat, g_hat ve model hatasi siniri F
            [f_hat, g_hat, F] = obj.nominal_model_hesapla(arac_durumu, vx_guvenli);

            % 6. Esdeger kontrol
            u_hat = vx_guvenli^2 * egrilik - f_hat - obj.lambda_1 * e_y_nokta - obj.lambda_2 * e_psi_nokta;

            % 7. Tam kontrol kurali (sgn yerine sinir tabakali sat)
            delta_smc = (u_hat - obj.K * doyur(s / obj.Phi, -1, 1)) / g_hat;

            % 8. Eyleyici fiziksel ve acisal hiz limitlerini uygula
            direksiyon_komutu = obj.eyleyici_limitlerini_uygula(delta_smc, obj.ornekleme_zamani);
            obj.onceki_direksiyon_acisi = direksiyon_komutu;

            gecen_sure = toc(zaman_baslangic);

            ek_bilgi = struct();
            ek_bilgi.direksiyon_komutu = direksiyon_komutu;
            ek_bilgi.delta_smc = delta_smc;
            ek_bilgi.hata_vektoru = hata_vektoru;
            ek_bilgi.yanal_hata = e_y;
            ek_bilgi.yonelme_hatasi = e_psi;
            ek_bilgi.s = s;
            ek_bilgi.u_hat = u_hat;
            ek_bilgi.F = F;
            ek_bilgi.K_gerekli = obj.beta_kazanc * (F + obj.eta) + (obj.beta_kazanc - 1) * abs(u_hat);
            ek_bilgi.doyumda = abs(direksiyon_komutu - delta_smc) > 1e-9;
            ek_bilgi.hesaplama_suresi = gecen_sure;
            ek_bilgi.basarili = true;
            ek_bilgi.hedef_nokta = hedef_nokta;
            ek_bilgi.egrilik = egrilik;
        end

        %% =================================================================
        % 3. NOMINAL MODEL
        % =================================================================
        function [f_hat, g_hat, F] = nominal_model_hesapla(obj, arac_durumu, vx)
            % NOMINAL_MODEL_HESAPLA e_y_ikinokta = f_y + g_y * delta - vx^2 * kappa modelini uretir.
            %
            % delta uygulanmadan once cos(delta) bir onceki adimin degeriyle hesaplanir
            % (eyleyici hiz siniri nedeniyle adim basina degisim kucuktur).
            m  = obj.arac_kutlesi;
            lf = obj.on_dingil_mesafesi;
            lr = obj.arka_dingil_mesafesi;
            C  = obj.lastik_rijitligi_tasarim;

            cos_delta = cos(arac_durumu.delta);
            on_kayma   = atan((arac_durumu.vy + lf * arac_durumu.r) / vx);
            arka_kayma = -atan((arac_durumu.vy - lr * arac_durumu.r) / vx);

            f_hat = C * (-on_kayma * cos_delta + arka_kayma) / m;
            g_hat = C * cos_delta / m;

            % |f_y - f_hat| <= F : akslar bagimsiz degisebilir kabul edilir
            dC = obj.lastik_rijitligi_maks - C;
            F = dC * (abs(on_kayma) * cos_delta + abs(arka_kayma)) / m + obj.model_hata_payi;
        end

        %% =================================================================
        % 4. HATA DINAMIGI VE YORUNGE GEOMETRISI HESAPLARI
        % =================================================================
        function hata_vektoru = hata_dinamigi_hesapla(~, arac_durumu, hedef_nokta, vx, egrilik)
            % HATA_DINAMIGI_HESAPLA Yanal pozisyon, yanal hiz, sapma ve sapma hizi hatalarini bulur.
            %
            % hedef_nokta: [x_ref, y_ref, psi_ref]
            dx = arac_durumu.x - hedef_nokta(1);
            dy = arac_durumu.y - hedef_nokta(2);
            psi_ref = hedef_nokta(3);

            e_y = dy * cos(psi_ref) - dx * sin(psi_ref);
            e_psi = aci_normallestir(arac_durumu.psi - psi_ref);
            e_y_nokta = arac_durumu.vy * cos(e_psi) + vx * sin(e_psi);
            e_psi_nokta = arac_durumu.r - vx * egrilik;

            hata_vektoru = [e_y; e_y_nokta; e_psi; e_psi_nokta];
        end

        function [hedef_nokta, egrilik] = referans_nokta_tespit_et(~, x, y, referans_yol)
            % REFERANS_NOKTA_TESPIT_ET Yol matrisi veya skaler serit hedefine gore izdusum noktasini bulur.
            if isscalar(referans_yol)
                % Skaler hedef (orn: y_hedef = 0.0) -> duz serit kabul edilir
                hedef_nokta = [x, referans_yol, 0.0];
                egrilik = 0.0;
                return;
            end
            if size(referans_yol, 2) < 5
                error('Desteklenmeyen referans_yol bicimi. Skaler hedef serit y degeri veya [N x 5] matris olmalidir.');
            end

            [~, en_yakin_indeks] = min((referans_yol(:, 1) - x).^2 + (referans_yol(:, 2) - y).^2);
            n = size(referans_yol, 1);
            i1 = min(en_yakin_indeks, n - 1);

            % En yakin nokta aracin onundeyse izdusum bir onceki segmente duser. Bu secim
            % yapilmazsa psi_ref ve kappa basamakli degisir, sinir tabakasi kazanci da bunu
            % direksiyon titresimine cevirir.
            if i1 > 1 && ([x, y] - referans_yol(i1, 1:2)) * (referans_yol(i1 + 1, 1:2) - referans_yol(i1, 1:2))' < 0
                i1 = i1 - 1;
            end
            p1 = referans_yol(i1, :);
            p2 = referans_yol(i1 + 1, :);

            % Iki ardisik nokta arasinda dogrusal projeksiyon
            v_yol = p2(1:2) - p1(1:2);
            u = 0.0;
            if norm(v_yol) > 1e-4
                u = doyur(([x, y] - p1(1:2)) * v_yol' / norm(v_yol)^2, 0.0, 1.0);
            end

            hedef_nokta = [p1(1:2) + u * v_yol, p1(3) + u * aci_normallestir(p2(3) - p1(3))];
            egrilik = p1(5) + u * (p2(5) - p1(5));
        end

        function sinirli_direksiyon = eyleyici_limitlerini_uygula(obj, ham_direksiyon, dt)
            % EYLEYICI_LIMITLERINI_UYGULA Direksiyon acisi ve acisal degisim hizini fiziksel sinirlara baglar.
            maks_degisim = obj.maks_direksiyon_hizi * dt;
            hiz_sinirli = obj.onceki_direksiyon_acisi + ...
                doyur(ham_direksiyon - obj.onceki_direksiyon_acisi, -maks_degisim, maks_degisim);
            sinirli_direksiyon = doyur(hiz_sinirli, obj.min_direksiyon_acisi, obj.maks_direksiyon_acisi);
        end

        %% =================================================================
        % 5. YARDIMCI VE YONETIM METOTLARI
        % =================================================================
        function durum_sifirla(obj)
            % DURUM_SIFIRLA Kontrolcunun dahili bellegini sifirlar.
            obj.onceki_direksiyon_acisi = 0.0;
        end
    end

    methods (Access = private)
        function deger = alan_oku(~, s, alan_adi, varsayilan)
            if isfield(s, alan_adi) && ~isempty(s.(alan_adi))
                deger = s.(alan_adi);
            else
                deger = varsayilan;
            end
        end
    end
end
