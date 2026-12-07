classdef YanalKontrolUyarlayici < handle
    % REV1 yanal kontrolcusunu ortak yol ve arac arayuzune baglar.
    properties (Access = private)
        hesapla
        params
        dt
        mem = struct()
    end

    methods (Static)
        function obj = olustur(kod, arac, dt)
            switch lower(kod)
                case 'mpc'
                    obj = YanalMPC(arac, dt);
                case 'lqr'
                    obj = YanalLQR(arac, dt);
                case 'ndi'
                    obj = YanalNDI(arac, dt);
                otherwise
                    error('Bilinmeyen yanal kontrolcu: %s', kod);
            end
        end
    end

    methods
        function obj = YanalKontrolUyarlayici(hesapla, arac, dt)
            obj.hesapla = hesapla;
            obj.params = arac;
            obj.params.CAF_NOM = 150000;
            obj.params.CAR_NOM = 150000;
            obj.params.DELTA_MAX = arac.maks_direksiyon_acisi;
            obj.dt = dt;
        end

        function [delta_raw, bilgi] = kontrol_hesapla(obj, ego, yol, ~)
            baslangic = tic;
            [nokta, egrilik] = yol_izdusumu(ego.x, ego.y, yol);
            % Anlik teget eksenlerinde yolun y konumu ve egimi sifirdir.
            % Normal ivme, yol egriligi ve teget boyunca hizdan gelir.
            psi = nokta(3);
            ey = -(ego.x-nokta(1))*sin(psi) + (ego.y-nokta(2))*cos(psi);
            ego.y = ey;
            ego.psi = aci_normallestir(ego.psi - psi);
            teget_hiz = ego.vx*cos(ego.psi) - ego.vy*sin(ego.psi);
            ref = struct('y', 0, 'dy', 0, 'ddy', egrilik*teget_hiz^2, 'kappa', egrilik);
            [delta_raw, bilgi] = obj.referans_izle(ego, ref);
            % Ortak AracModel aci ve hiz sinirlarini adim_ilerlet icinde uygular.
            bilgi.delta_raw = delta_raw;
            bilgi.yanal_hata = ey;
            bilgi.hesaplama_suresi = toc(baslangic);
        end

        function [delta_raw, bilgi] = referans_izle(obj, ego, ref)
            obj.mem.delta_applied_prev = ego.delta;
            [delta_raw, obj.mem, bilgi] = obj.hesapla(ego, ref, obj.params, obj.dt, obj.mem);
        end
    end
end
