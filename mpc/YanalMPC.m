classdef YanalMPC < handle
    % YANALMPC Otonom araclar icin nesne tabanli ve moduler Yanal MPC kontrolcusu.
    %
    % 4 Serbestlik Dereceli Yanal Dinamik Bisiklet Modeli uzerinden durum-uzay
    % hata denklemlerini (e_y, e_y_nokta, e_psi, e_psi_nokta) kullanarak optimal
    % on tekerlek direksiyon acisini (delta) hesaplar.
    %
    % Bu sinif 'path-tracking-zsj' mimarisini duzelterek gelistirir ve
    % 'mkm_cbf_deneme' simülasyon ortamiyla tam entegre calisir.
    %
    % MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    properties
        % --- ARAC FIZIKSEL PARAMETRELERI ---
        arac_kutlesi            % Toplam arac kutlesi [kg] (m)
        eylemsizlik_momenti_z   % Z ekseni etrafindaki eylemsizlik momenti [kg*m^2] (Iz)
        on_dingil_mesafesi      % Agirlik merkezinin on dingile uzakligi [m] (lf)
        arka_dingil_mesafesi    % Agirlik merkezinin arka dingile uzakligi [m] (lr)
        dingil_mesafesi         % Toplam dingil mesafesi [m] (L = lf + lr)
        on_lastik_rijitligi     % On aks tekerlek kose donus direngenligi [N/rad] (Caf)
        arka_lastik_rijitligi   % Arka aks tekerlek kose donus direngenligi [N/rad] (Car)

        % --- MPC KONTROLCU HIPERPARAMETRELERI ---
        ornekleme_zamani        % Kontrol cevrim suresi [s] (Ts)
        tahmin_ufku             % Kestirim ufku adim sayisi (Np)
        kontrol_ufku            % Kontrol ufku adim sayisi (Nc)
        durum_agirlik_matrisi_Q % Durum hatasi agirlik matrisi (4x4)
        kontrol_agirlik_matrisi_R % Kontrol eforu agirlik matrisi (1x1)
        kontrol_degisim_agirlik_matrisi_R_delta % Direksiyon turev agirligi (1x1)

        % --- FIZIKSEL VE EYLİYİCİ KISITLARI ---
        maks_direksiyon_acisi   % Maksimum direksiyon acisi [rad] (delta_maks)
        min_direksiyon_acisi    % Minimum direksiyon acisi [rad] (delta_min)
        maks_direksiyon_hizi    % Maksimum direksiyon acisal degisim hizi [rad/s] (delta_nokta_maks)

        % --- DAHILI DURUM VE BELLEK ---
        onceki_direksiyon_acisi     % Bir onceki kontrol adiminda uygulanan toplam direksiyon [rad]
        onceki_delta_geri_besleme   % Bir onceki kontrol adiminda cozulmus geri besleme acisi [rad]
        yumusatma_katsayisi         % EPS direksiyon yumusatma filtresi katsayisi (0.0..1.0)
        ayriklastirma_yontemi       % 'tustin' veya 'zoh'
        cozucu_ayarlari             % quadprog optimoptions yapisi
        son_cozum_bilgisi           % Son cozum istatistikleri (sure, exitflag, maliyet vb.)
    end

    methods
        %% =================================================================
        % 1. YAPICI METOT (CONSTRUCTOR)
        % =================================================================
        function obj = YanalMPC(parametreler)
            % YanalMPC sinifini verilen parametre yapisiyla baslatir.
            if nargin < 1 || isempty(parametreler)
                parametreler = struct();
            end

            % Varsayilan arac parametreleri (mkm_cbf_deneme ile birebir uyumlu)
            obj.arac_kutlesi          = obj.alan_oku(parametreler, 'arac_kutlesi', 1650.0);
            obj.eylemsizlik_momenti_z = obj.alan_oku(parametreler, 'eylemsizlik_momenti_z', 3234.0);
            obj.on_dingil_mesafesi    = obj.alan_oku(parametreler, 'on_dingil_mesafesi', 1.11);
            obj.arka_dingil_mesafesi  = obj.alan_oku(parametreler, 'arka_dingil_mesafesi', 1.74);
            obj.dingil_mesafesi       = obj.on_dingil_mesafesi + obj.arka_dingil_mesafesi;
            obj.on_lastik_rijitligi   = obj.alan_oku(parametreler, 'on_lastik_rijitligi', 150000.0);
            obj.arka_lastik_rijitligi = obj.alan_oku(parametreler, 'arka_lastik_rijitligi', 150000.0);

            % MPC Parametreleri
            obj.ornekleme_zamani = obj.alan_oku(parametreler, 'ornekleme_zamani', 0.05);
            obj.tahmin_ufku      = obj.alan_oku(parametreler, 'tahmin_ufku', 15);
            obj.kontrol_ufku     = obj.alan_oku(parametreler, 'kontrol_ufku', 5);

            % Agirlik Matrisleri (Titresimsiz konforlu surus icin optimize edilmistir)
            q_varsayilan = diag([3.5, 0.3, 10.0, 0.8]); % [e_y, e_y_nokta, e_psi, e_psi_nokta]
            obj.durum_agirlik_matrisi_Q = obj.alan_oku(parametreler, 'durum_agirlik_matrisi_Q', q_varsayilan);
            obj.kontrol_agirlik_matrisi_R = obj.alan_oku(parametreler, 'kontrol_agirlik_matrisi_R', 2.0);
            obj.kontrol_degisim_agirlik_matrisi_R_delta = obj.alan_oku(parametreler, 'kontrol_degisim_agirlik_matrisi_R_delta', 150.0);
            obj.yumusatma_katsayisi = obj.alan_oku(parametreler, 'yumusatma_katsayisi', 0.80);

            % Eyleyici Limitleri
            deg2rad = pi / 180;
            obj.maks_direksiyon_acisi = obj.alan_oku(parametreler, 'maks_direksiyon_acisi', 25 * deg2rad);
            obj.min_direksiyon_acisi  = obj.alan_oku(parametreler, 'min_direksiyon_acisi', -25 * deg2rad);
            obj.maks_direksiyon_hizi  = obj.alan_oku(parametreler, 'maks_direksiyon_hizi', 40 * deg2rad); % 40 deg/s

            % Ayrıklaştırma ve Çözücü Ayarları
            obj.ayriklastirma_yontemi = obj.alan_oku(parametreler, 'ayriklastirma_yontemi', 'tustin');
            obj.onceki_direksiyon_acisi = 0.0;
            obj.onceki_delta_geri_besleme = 0.0;
            obj.cozucu_ayarlari = optimoptions('quadprog', ...
                'Display', 'off', ...
                'Algorithm', 'interior-point-convex', ...
                'MaxIterations', 200);

            obj.son_cozum_bilgisi = struct('exitflag', 0, 'hesaplama_suresi', 0, 'hata_vektoru', zeros(4,1));
        end

        %% =================================================================
        % 2. ANA KONTROL HESAPLAMA METODU
        % =================================================================
        function [direksiyon_komutu, ek_bilgi] = kontrol_hesapla(obj, arac_durumu, referans_yol, boylamasina_hiz)
            % KONTROL_HESAPLA Arac durumunu ve referans yolu alarak optimal direksiyon acisini uretir.
            %
            % Girdiler:
            %   arac_durumu     : struct (x, y, psi, vx, vy, r) ya da vektor
            %   referans_yol    : [N x 5] yol matrisi ya da skaler hedef serit y_hedef
            %   boylamasina_hiz : opsiyonel ileri hiz [m/s]
            %
            % Ciktilar:
            %   direksiyon_komutu : Eyleyiciye iletilecek optimal on tekerlek acisi [rad]
            %   ek_bilgi          : Detayli tani, hata ve QP bilgisi

            if nargin < 4 || isempty(boylamasina_hiz)
                boylamasina_hiz = [];
            end

            zaman_baslangic = tic;

            % 1. Arac durumunu ve ileri yonlu hizi cozumle
            [konum_x, konum_y, psi_arac, vx, vy, r_arac] = obj.arac_durumu_ayikla(arac_durumu, boylamasina_hiz);
            vx_guvenli = max(vx, 0.5); % Sifira bolunmeyi onleyici guvenlik siniri

            % 2. Referans noktayi ve yol egriligini tespit et
            [hedef_nokta, egrilik] = obj.referans_nokta_tespit_et(konum_x, konum_y, referans_yol);

            % 3. Yanal hata vektörünü hesapla: e = [e_y, e_y_nokta, e_psi, e_psi_nokta]'
            hata_vektoru = obj.hata_dinamigi_hesapla(konum_x, konum_y, psi_arac, vy, r_arac, hedef_nokta, vx_guvenli, egrilik);

            % 4. Surekli durum matrislerini olustur A_c(vx), B_c
            [Ac, Bc] = obj.surekli_model_matrisleri_olustur(vx_guvenli);

            % 5. Matrisleri ayriklastir A_d, B_d
            [Ad, Bd] = obj.ayrik_model_matrisleri_hesapla(Ac, Bc, obj.ornekleme_zamani);

            % 6. Yol egriligi icin ileri besleme acisini hesapla (Feedforward)
            delta_ileri = obj.ileri_besleme_acisi_hesapla(egrilik, vx_guvenli);

            % 7. QP optimizasyon problemini kur
            [H, f, A_ineq, b_ineq, lb, ub] = obj.qp_problemi_kur(Ad, Bd, hata_vektoru, delta_ileri);

            % 8. QP cozucuyu calistir
            [delta_geri_besleme, basarili, cikis_bayragi] = obj.qp_cozucu(H, f, A_ineq, b_ineq, lb, ub);

            % 9. Geri besleme ve ileri beslemeyi birlestir
            ham_direksiyon = delta_geri_besleme + delta_ileri;

            % 10. Birinci derece gecikme filtresi ile titresimleri onle
            filtreli_direksiyon = obj.yumusatma_katsayisi * ham_direksiyon + ...
                                  (1 - obj.yumusatma_katsayisi) * obj.onceki_direksiyon_acisi;

            % 11. Eyleyici fiziksel ve acisal hiz limitlerini uygula
            direksiyon_komutu = obj.eyleyici_limitlerini_uygula(filtreli_direksiyon, obj.ornekleme_zamani);

            % 12. Dahili bellegi guncelle
            obj.onceki_direksiyon_acisi = direksiyon_komutu;
            obj.onceki_delta_geri_besleme = delta_geri_besleme;
            gecen_sure = toc(zaman_baslangic);

            % Tani bilgilerini kaydet
            obj.son_cozum_bilgisi.hesaplama_suresi = gecen_sure;
            obj.son_cozum_bilgisi.exitflag = cikis_bayragi;
            obj.son_cozum_bilgisi.hata_vektoru = hata_vektoru;

            ek_bilgi = struct();
            ek_bilgi.delta_geri_besleme = delta_geri_besleme;
            ek_bilgi.delta_ileri = delta_ileri;
            ek_bilgi.direksiyon_komutu = direksiyon_komutu;
            ek_bilgi.hata_vektoru = hata_vektoru;
            ek_bilgi.yanal_hata = hata_vektoru(1);
            ek_bilgi.yonelme_hatasi = hata_vektoru(3);
            ek_bilgi.hesaplama_suresi = gecen_sure;
            ek_bilgi.basarili = basarili;
            ek_bilgi.hedef_nokta = hedef_nokta;
            ek_bilgi.egrilik = egrilik;
        end

        %% =================================================================
        % 3. SUREKLI VE AYRIK ZAMAN MODEL MATRISLERI
        % =================================================================
        function [Ac, Bc] = surekli_model_matrisleri_olustur(obj, vx)
            % SUREKLI_MODEL_MATRISLERI_OLUSTUR Hiza bagli dogrusal yanal durum-uzay matrislerini uretir.
            m  = obj.arac_kutlesi;
            Iz = obj.eylemsizlik_momenti_z;
            lf = obj.on_dingil_mesafesi;
            lr = obj.arka_dingil_mesafesi;
            Cf = obj.on_lastik_rijitligi;
            Cr = obj.arka_lastik_rijitligi;

            % Durumlar: e = [e_y, e_y_nokta, e_psi, e_psi_nokta]'
            Ac = zeros(4, 4);
            Ac(1, 2) = 1.0;
            Ac(2, 2) = -(Cf + Cr) / (m * vx);
            Ac(2, 3) = (Cf + Cr) / m;
            Ac(2, 4) = -(lf * Cf - lr * Cr) / (m * vx);
            Ac(3, 4) = 1.0;
            Ac(4, 2) = -(lf * Cf - lr * Cr) / (Iz * vx);
            Ac(4, 3) = (lf * Cf - lr * Cr) / Iz;
            Ac(4, 4) = -(lf^2 * Cf + lr^2 * Cr) / (Iz * vx);

            % Girdi: u = delta
            Bc = zeros(4, 1);
            Bc(2, 1) = Cf / m;
            Bc(4, 1) = lf * Cf / Iz;
        end

        function [Ad, Bd] = ayrik_model_matrisleri_hesapla(obj, Ac, Bc, Ts)
            % AYRIK_MODEL_MATRISLERI_HESAPLA Tustin (Bilinear) veya ZOH ile ayriklastirma yapar.
            n = size(Ac, 1);
            I = eye(n);

            if strcmpi(obj.ayriklastirma_yontemi, 'tustin')
                % Tustin: Ad = (I - Ts/2 * Ac)^(-1) * (I + Ts/2 * Ac)
                %         Bd = (I - Ts/2 * Ac)^(-1) * Bc * Ts
                sol_carpan = (I - 0.5 * Ts * Ac);
                Ad = sol_carpan \ (I + 0.5 * Ts * Ac);
                Bd = sol_carpan \ (Bc * Ts);
            else
                % ZOH / Matrix Exponential
                Ad = expm(Ac * Ts);
                Bd = (Ad - I) * (Ac \ Bc);
            end
        end

        %% =================================================================
        % 4. HATA DINAMIGI VE YORUNGE GEOMETRISI HESAPLARI
        % =================================================================
        function hata_vektoru = hata_dinamigi_hesapla(obj, x, y, psi, vy, r, hedef_nokta, vx, egrilik)
            % HATA_DINAMIGI_HESAPLA Yanal pozisyon, yanal hiz, sapma ve sapma hizi hatalarini bulur.
            %
            % hedef_nokta: [x_ref, y_ref, psi_ref]
            dx = x - hedef_nokta(1);
            dy = y - hedef_nokta(2);
            psi_ref = hedef_nokta(3);

            % 1. Yanal mesafe hatasi e_y:
            % Frenet cercevesine gore izdusum (yol vektorune dik sapma)
            e_y = dy * cos(psi_ref) - dx * sin(psi_ref);

            % 2. Yonelme acisi hatasi e_psi:
            e_psi = aci_normallestir(psi - psi_ref);

            % 3. Yanal hata degisim hizi e_y_nokta = vy + vx * sin(e_psi) approx vy + vx * e_psi
            e_y_nokta = vy + vx * sin(e_psi);

            % 4. Sapma hizi hatasi e_psi_nokta = r - r_des (burada r_des = vx * kappa)
            r_hedef = vx * egrilik;
            e_psi_nokta = r - r_hedef;

            hata_vektoru = [e_y; e_y_nokta; e_psi; e_psi_nokta];
        end

        function [hedef_nokta, egrilik] = referans_nokta_tespit_et(obj, x, y, referans_yol)
            % REFERANS_NOKTA_TESPIT_ET Yol matrisi veya skaler serit hedefine gore izdusum noktasini bulur.
            if isscalar(referans_yol)
                % Skaler hedef (orn: y_hedef = 0.0) -> duz serit kabul edilir
                hedef_nokta = [x, referans_yol, 0.0];
                egrilik = 0.0;
            elseif size(referans_yol, 2) >= 3
                % [X, Y, Psi, (R), (Kappa)] yol matrisi
                [hedef_nokta, egrilik] = obj.en_yakin_noktayi_bul([x, y], referans_yol);
            else
                error('Desteklenmeyen referans_yol bicimi. Skaler hedef serit y degeri veya [N x 3..5] matris olmalidir.');
            end
        end

        function [hedef_nokta, egrilik, en_yakin_indeks] = en_yakin_noktayi_bul(obj, konum_xy, yol_matrisi)
            % EN_YAKIN_NOKTAYI_BUL Verilen xy konumuna en yakin yol noktasini ve yerel izdusumu hesaplar.
            X = yol_matrisi(:, 1);
            Y = yol_matrisi(:, 2);
            mesafeler_kare = (X - konum_xy(1)).^2 + (Y - konum_xy(2)).^2;
            [~, en_yakin_indeks] = min(mesafeler_kare);

            n = size(yol_matrisi, 1);
            p1 = yol_matrisi(en_yakin_indeks, :);
            if en_yakin_indeks < n
                p2 = yol_matrisi(en_yakin_indeks + 1, :);
            else
                p2 = p1;
            end

            % Iki ardisik nokta arasinda dogrusal projeksiyon
            v_yol = p2(1:2) - p1(1:2);
            norm_v = norm(v_yol);
            if norm_v > 1e-4
                u = (konum_xy - p1(1:2)) * (v_yol') / (norm_v^2);
                u = max(min(u, 1.0), 0.0); % [0, 1] araliginda sinirla
                proj_xy = p1(1:2) + u * v_yol;
                proj_psi = p1(3) + u * aci_normallestir(p2(3) - p1(3));
            else
                proj_xy = p1(1:2);
                proj_psi = p1(3);
            end

            hedef_nokta = [proj_xy(1), proj_xy(2), proj_psi];

            % Sürekli eğrilik enterpolasyonu (Kesikli zıplamaları önler)
            if size(yol_matrisi, 2) >= 5
                k1 = p1(5);
                k2 = p2(5);
                egrilik = k1 + u * (k2 - k1);
            elseif size(yol_matrisi, 2) >= 4 && yol_matrisi(en_yakin_indeks, 4) > 0
                r1 = max(p1(4), 1e-3);
                r2 = max(p2(4), 1e-3);
                r_int = r1 + u * (r2 - r1);
                egrilik = 1.0 / r_int;
            else
                egrilik = 0.0;
            end
        end

        function delta_ileri = ileri_besleme_acisi_hesapla(obj, egrilik, vx)
            % ILERI_BESLEME_ACISI_HESAPLA Egrilik ve arac dinamigine gore ileri besleme direksiyon acisi uretir.
            if abs(egrilik) < 1e-5
                delta_ileri = 0.0;
                return;
            end

            m  = obj.arac_kutlesi;
            lf = obj.on_dingil_mesafesi;
            lr = obj.arka_dingil_mesafesi;
            L  = obj.dingil_mesafesi;
            Cf = obj.on_lastik_rijitligi;
            Cr = obj.arka_lastik_rijitligi;

            % Yetersiz donus katsayisi (Understeer Gradient) Kv:
            Kv = (m / L) * (lr / Cf - lf / Cr);

            % Kararli durum direksiyon acisi: delta_ff = arctan(L * kappa + Kv * vx^2 * kappa)
            ham_aci = atan(L * egrilik + Kv * (vx^2) * egrilik);
            delta_ileri = aci_normallestir(ham_aci);
        end

        %% =================================================================
        % 5. QP PROBLEMI FORMULASYONU VE COZUCU
        % =================================================================
        function [H, f, A_ineq, b_ineq, lb, ub] = qp_problemi_kur(obj, Ad, Bd, hata_vektoru, delta_ileri)
            % QP_PROBLEMI_KUR Yogunlastirilmis (condensed) QP matrislerini insa eder.
            if nargin < 5 || isempty(delta_ileri)
                delta_ileri = 0.0;
            end

            Np = obj.tahmin_ufku;
            Nc = obj.kontrol_ufku;
            nx = size(Ad, 1); % 4
            nu = size(Bd, 2); % 1

            % 1. Tahmin matrisleri: X = M * x0 + K * U
            M = zeros(nx * Np, nx);
            A_kuvvet = eye(nx);
            for i = 1:Np
                A_kuvvet = A_kuvvet * Ad;
                M((i-1)*nx + 1 : i*nx, :) = A_kuvvet;
            end

            K = zeros(nx * Np, nu * Nc);
            for i = 1:Np
                for j = 1:Nc
                    if i >= j
                        if j < Nc
                            K((i-1)*nx + 1 : i*nx, (j-1)*nu + 1 : j*nu) = (Ad^(i - j)) * Bd;
                        else
                            % j == Nc durumunda kontrol girisi son degerinde sabit tutulur
                            toplam_b = zeros(nx, nu);
                            for m_idx = 0:(i - Nc)
                                toplam_b = toplam_b + (Ad^m_idx) * Bd;
                            end
                            K((i-1)*nx + 1 : i*nx, (j-1)*nu + 1 : j*nu) = toplam_b;
                        end
                    end
                end
            end

            % 2. Blok agirlik matrisleri Q_bar, R_bar, R_delta_bar
            Q_bar = kron(eye(Np), obj.durum_agirlik_matrisi_Q);
            R_bar = kron(eye(Nc), obj.kontrol_agirlik_matrisi_R);
            R_delta_bar = kron(eye(Nc), obj.kontrol_degisim_agirlik_matrisi_R_delta);

            % 3. Fark matrisi D (Delta U = D * U - E * u_onceki)
            D = eye(Nc);
            for i = 2:Nc
                D(i, i-1) = -1.0;
            end
            E = zeros(Nc, 1);
            E(1, 1) = 1.0;
            u_onceki = obj.onceki_delta_geri_besleme;

            % 4. Kuadratik maliyet matrisi H ve dogrusal terim f:
            % J = U' * H * U / 2 + f' * U
            H = 2 * (K' * Q_bar * K + R_bar + D' * R_delta_bar * D);
            H = 0.5 * (H + H'); % Sayisal simetriyi garanti et

            f = 2 * (K' * Q_bar * M * hata_vektoru - D' * R_delta_bar * E * u_onceki);

            % 5. Eyleyici aci limitleri (Toplam direksiyon icin lb, ub)
            lb = (obj.min_direksiyon_acisi - delta_ileri) * ones(Nc, 1);
            ub = (obj.maks_direksiyon_acisi - delta_ileri) * ones(Nc, 1);

            % 6. Eyleyici acisal hiz (slew rate) limitleri:
            % delta_min_hiz * Ts <= u_k - u_{k-1} <= delta_maks_hiz * Ts
            delta_u_maks = obj.maks_direksiyon_hizi * obj.ornekleme_zamani;
            delta_u_min  = -obj.maks_direksiyon_hizi * obj.ornekleme_zamani;

            % D * U <= delta_u_maks + E * u_onceki
            % -D * U <= -delta_u_min - E * u_onceki
            A_ineq = [D; -D];
            b_ineq = [delta_u_maks * ones(Nc, 1) + E * u_onceki; ...
                     -delta_u_min * ones(Nc, 1) - E * u_onceki];
        end

        function [u_opt, basarili, cikis_bayragi] = qp_cozucu(obj, H, f, A_ineq, b_ineq, lb, ub)
            % QP_COZUCU quadprog ile kuadratik problemi cozer; basarisizlikta emniyetli cozum dondurur.
            Nc = obj.kontrol_ufku;
            u0 = obj.onceki_delta_geri_besleme * ones(Nc, 1);

            % Baslangic noktasini sinirlar icine al
            u0 = max(min(u0, ub), lb);

            [U_sonuc, ~, cikis_bayragi] = quadprog(H, f, A_ineq, b_ineq, [], [], lb, ub, u0, obj.cozucu_ayarlari);

            if cikis_bayragi > 0 && ~isempty(U_sonuc)
                u_opt = U_sonuc(1);
                basarili = true;
            else
                % Cozum basarisiz olduysa emniyetli geri cekilme (fallback)
                % Onceki kontrol degerini koru veya sinirlandir
                basarili = false;
                u_opt = obj.onceki_direksiyon_acisi;
            end
        end

        function sinirli_direksiyon = eyleyici_limitlerini_uygula(obj, ham_direksiyon, dt)
            % EYLEYICI_LIMITLERINI_UYGULA Direksiyon acisi ve acisal degisim hizini fiziksel sinirlara baglar.
            % Acisal hiz limiti:
            maks_degisim = obj.maks_direksiyon_hizi * dt;
            delta_degisim = ham_direksiyon - obj.onceki_direksiyon_acisi;
            delta_degisim_sinirli = max(min(delta_degisim, maks_degisim), -maks_degisim);

            direksiyon_hiz_sinirli = obj.onceki_direksiyon_acisi + delta_degisim_sinirli;

            % Mutlak aci limiti:
            sinirli_direksiyon = max(min(direksiyon_hiz_sinirli, obj.maks_direksiyon_acisi), obj.min_direksiyon_acisi);
        end

        %% =================================================================
        % 6. YARDIMCI VE YONETIM METOTLARI
        % =================================================================
        function durum_sifirla(obj)
            % DURUM_SIFIRLA Kontrolcunun dahili gecmisini ve bellegini sifirlar.
            obj.onceki_direksiyon_acisi = 0.0;
            obj.onceki_delta_geri_besleme = 0.0;
            obj.son_cozum_bilgisi = struct('exitflag', 0, 'hesaplama_suresi', 0, 'hata_vektoru', zeros(4,1));
        end

        function parametreleri_guncelle(obj, yeni_parametreler)
            % PARAMETRELERI_GUNCELLE Dinamik hiperparametre guncellemesi saglar.
            alanlar = fieldnames(yeni_parametreler);
            for k = 1:length(alanlar)
                alan = alanlar{k};
                if isprop(obj, alan)
                    obj.(alan) = yeni_parametreler.(alan);
                end
            end
        end
    end

    methods (Access = private)
        function deger = alan_oku(~, s, alan_adi, varsayilan)
            if (isstruct(s) && isfield(s, alan_adi) && ~isempty(s.(alan_adi))) || ...
               (isobject(s) && isprop(s, alan_adi) && ~isempty(s.(alan_adi)))
                deger = s.(alan_adi);
            else
                deger = varsayilan;
            end
        end

        function [x, y, psi, vx, vy, r] = arac_durumu_ayikla(~, arac_durumu, boylamasina_hiz)
            if isstruct(arac_durumu) || isobject(arac_durumu)
                x = arac_durumu.x;
                y = arac_durumu.y;
                psi = arac_durumu.psi;
                if (isstruct(arac_durumu) && isfield(arac_durumu, 'vx')) || (isobject(arac_durumu) && isprop(arac_durumu, 'vx'))
                    vx = arac_durumu.vx;
                elseif (isstruct(arac_durumu) && isfield(arac_durumu, 'v')) || (isobject(arac_durumu) && isprop(arac_durumu, 'v'))
                    vx = arac_durumu.v;
                elseif nargin >= 3 && ~isempty(boylamasina_hiz)
                    vx = boylamasina_hiz;
                else
                    vx = 15.0;
                end
                vy = 0.0;
                if (isstruct(arac_durumu) && isfield(arac_durumu, 'vy')) || (isobject(arac_durumu) && isprop(arac_durumu, 'vy'))
                    vy = arac_durumu.vy;
                end
                r = 0.0;
                if (isstruct(arac_durumu) && isfield(arac_durumu, 'r')) || (isobject(arac_durumu) && isprop(arac_durumu, 'r'))
                    r = arac_durumu.r;
                end
            elseif isvector(arac_durumu)
                x = arac_durumu(1);
                y = arac_durumu(2);
                psi = arac_durumu(3);
                if length(arac_durumu) >= 4
                    vx = arac_durumu(4);
                elseif nargin >= 3 && ~isempty(boylamasina_hiz)
                    vx = boylamasina_hiz;
                else
                    vx = 15.0;
                end
                vy = 0.0;
                if length(arac_durumu) >= 5; vy = arac_durumu(5); end
                r = 0.0;
                if length(arac_durumu) >= 6; r = arac_durumu(6); end
            else
                error('arac_durumu bir struct veya numerik vektor olmalidir.');
            end
        end
    end
end
