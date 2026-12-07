classdef SurusSimulasyonu < handle
    % Konsol, kokpit ve toplu test ayni fizik ve karar adimini kullanir.
    properties (SetAccess = private)
        senaryo
        arac
        trafik
        dt = 0.05
        adim_sayisi
        carpilanlar = {}
        sollama
        referans_yolu
        acil_fren
        log
    end
    properties (Access = private)
        planlayici
        kontrolcu
        boylamasina
    end
    methods
        function obj = SurusSimulasyonu(senaryo, kod, smc_ayarlari)
            obj.senaryo = senaryo;
            if isfield(senaryo,'dt'); obj.dt = senaryo.dt; end
            obj.adim_sayisi = floor(senaryo.simulasyon_suresi / obj.dt);
            p = senaryo.arac;
            obj.arac = AracModel(p);
            ilk = senaryo.ego_baslangic;
            obj.arac.durum_ayarla(ilk(1),ilk(2),ilk(3),ilk(4));
            obj.arac.gecmis_temizle(obj.adim_sayisi);
            obj.trafik = senaryo.cevre_araclar;
            obj.planlayici = OtonomKararPlanlayici();
            obj.sollama = isfield(senaryo,'sollama') && senaryo.sollama;
            obj.referans_yolu = senaryo.referans_yol(:,1:2);

            if isfield(senaryo,'acil_fren') && ~isempty(senaryo.acil_fren)
                obj.acil_fren = senaryo.acil_fren;
            else
                obj.acil_fren = struct('triggered',false,'veh_idx',0,'trigger_t',inf, ...
                    'start_t',inf,'dur',0,'accel',0,'min_v',0,'post_v_target',0);
            end

            if obj.sollama
                rng(42);
                obj.referans_yolu = nan(obj.adim_sayisi,2);
                obj.planlayici.sollama_baslat(ilk(2), senaryo.hedef_hiz, ilk(4));
            elseif ~strcmpi(kod,'cbf')
                obj.boylamasina = BoylamasinaCBF(p);
            end

            n = obj.adim_sayisi;
            obj.log = struct();
            obj.log.t             = (0:n-1)*obj.dt;
            obj.log.K             = nan(n,4);
            obj.log.rho           = nan(n,1);
            obj.log.raw           = nan(n,1);
            obj.log.target        = nan(n,1);
            obj.log.yref          = nan(n,1);
            obj.log.vref          = nan(n,1);
            obj.log.cpu_ms        = nan(n,1);
            obj.log.qp_ok         = false(n,1);
            obj.log.lane          = nan(n,1);
            obj.log.info          = cell(n,1);
            obj.log.fsm_state     = cell(n,1);
            obj.log.h_min         = nan(n,1);
            obj.log.h_fc          = nan(n,1);
            obj.log.h_ft          = nan(n,1);
            obj.log.h_bt          = nan(n,1);
            obj.log.h_ft_mon      = nan(n,1);
            obj.log.min_dist      = nan(n,1);
            obj.log.same_lane_gap = nan(n,1);

            switch lower(kod)
                case 'cbf'
                    obj.kontrolcu = YanalCBF(p);
                case 'smc'
                    ayar = struct('arac_kutlesi',p.M,'on_dingil_mesafesi',p.LF, ...
                        'arka_dingil_mesafesi',p.LR,'ornekleme_zamani',obj.dt, ...
                        'maks_direksiyon_acisi',p.maks_direksiyon_acisi, ...
                        'min_direksiyon_acisi',p.min_direksiyon_acisi, ...
                        'maks_direksiyon_hizi',p.maks_direksiyon_hizi);
                    if nargin >= 3 && ~isempty(smc_ayarlari)
                        alanlar = fieldnames(smc_ayarlari);
                        for i = 1:numel(alanlar)
                            ayar.(alanlar{i}) = smc_ayarlari.(alanlar{i});
                        end
                    end
                    obj.kontrolcu = YanalSMC(ayar);
                otherwise
                    obj.kontrolcu = YanalKontrolUyarlayici.olustur(kod,p,obj.dt);
            end
        end

        function adim = ilerlet(obj,k)
            ego = obj.arac.struct_al();
            s = obj.senaryo;
            t = (k-1)*obj.dt;

            if obj.sollama
                % S4: Ego 'L' durumundayken hedef seritteki on aracin ani frenini tetikle
                if ~obj.acil_fren.triggered && obj.acil_fren.veh_idx > 0 && ...
                   strcmp(obj.planlayici.sollama_durumu.fsm_state, 'L') && t >= obj.acil_fren.trigger_t
                    obj.acil_fren.triggered = true;
                    obj.acil_fren.start_t   = t;
                    obj.trafik(obj.acil_fren.veh_idx).v_target = obj.acil_fren.post_v_target;
                end

                [ref, hedef, a, ctrl, ok, h_diag] = obj.planlayici.sollama_planla( ...
                    ego,obj.trafik,t,obj.dt,s.arac);
                hiz = ctrl.v_d;
                karar = struct('karar',ctrl.fsm_state,'aciklama',ctrl.fsm_state);
                timer = tic;
                if isa(obj.kontrolcu,'YanalKontrolUyarlayici')
                    [delta,info] = obj.kontrolcu.referans_izle(ego,ref);
                elseif isa(obj.kontrolcu,'YanalCBF')
                    [delta,info] = obj.kontrolcu.kontrol_hesapla(ego,ref.y,hiz,obj.trafik);
                else
                    [~,info] = obj.kontrolcu.kontrol_hesapla(ego,ref.y,hiz);
                    delta = info.delta_smc;
                end
                adim.sure = toc(timer);
                ey = ego.y-ref.y;
                obj.referans_yolu(k,:) = [ego.x,ref.y];
                adim.yref = ref.y;
                adim.hedef = hedef;
                adim.serit = ctrl.current_lane_y;
                adim.qp_ok = ok;
                adim.h_diag = h_diag;

                % Adim basinda fiziksel araclar arasi mesafe kaydi
                [d_box, d_same] = compute_vehicle_clearance(ego, obj.trafik, s.arac);
                adim.min_dist = d_box;
                adim.same_lane_gap = d_same;

                % Log kaydi
                obj.log.cpu_ms(k)        = 1000*adim.sure;
                obj.log.raw(k)           = delta;
                obj.log.target(k)        = hedef;
                obj.log.yref(k)          = ref.y;
                obj.log.vref(k)          = hiz;
                obj.log.qp_ok(k)         = ok;
                obj.log.lane(k)          = ctrl.current_lane_y;
                obj.log.info{k}          = info;
                obj.log.fsm_state{k}     = ctrl.fsm_state;
                obj.log.h_min(k)         = h_diag.h_min;
                obj.log.h_fc(k)          = h_diag.h_fc;
                obj.log.h_ft(k)          = h_diag.h_ft;
                obj.log.h_bt(k)          = h_diag.h_bt;
                obj.log.h_ft_mon(k)      = h_diag.h_ft_mon;
                obj.log.min_dist(k)      = d_box;
                obj.log.same_lane_gap(k) = d_same;
                if isfield(info,'K'); obj.log.K(k,:) = info.K; end
                if isfield(info,'rho'); obj.log.rho(k) = info.rho; end
            else
                [yol,hiz,karar] = obj.planlayici.karar_ve_waypoint_uret( ...
                    obj.arac,s.referans_yol,s.hedef_hiz,s.engeller,obj.trafik);
                if isa(obj.kontrolcu,'YanalCBF')
                    [delta,info] = obj.kontrolcu.kontrol_hesapla(ego,yol,hiz,obj.trafik);
                    a = info.a_opt;
                else
                    [delta,info] = obj.kontrolcu.kontrol_hesapla(ego,yol,hiz);
                    a = obj.boylamasina.kontrol_hesapla(ego,hiz,s.engeller,obj.trafik);
                end
                adim.sure = info.hesaplama_suresi;
                ey = info.yanal_hata;
                if ~obj.planlayici.dinamik_waypoint_uret_aktif && ismember(karar.karar,{'SOLLAMA_SOL','SAGA_DONUS'})
                    karar.aciklama = 'Yol Takibi';
                end
            end

            assert(isscalar(delta) && isreal(delta) && isfinite(delta),'Gecersiz direksiyon komutu.');
            adim.info = info;
            adim.karar = karar;
            adim.hiz = hiz;
            adim.ey = ey;
            adim.ev = hiz - ego.vx;
            adim.raw = delta;
            nesneler = [s.engeller,obj.trafik];
            adim.risk = risk_hesapla(ego,ey,s.arac.LANE_WIDTH,nesneler);
            risk = adim.risk;
            temas = carpisma_guncelle({},obj.arac,nesneler);
            if ~isempty(temas); risk = 100; end
            obj.arac.adim_ilerlet(delta,a,obj.dt,ey,adim.ev,risk,k);
            obj.trafik = trafik_ilerlet(obj.trafik,ego,obj.dt,s,t,obj.acil_fren);
            obj.carpilanlar = union(obj.carpilanlar,temas,'stable');
            obj.carpilanlar = carpisma_guncelle(obj.carpilanlar,obj.arac,[s.engeller,obj.trafik]);
        end
    end
end

function risk = risk_hesapla(ego,ey,genislik,nesneler)
ttc = 10;
for i = 1:numel(nesneler)
    arac = nesneler(i);
    dx = arac.x-ego.x;
    dv = ego.vx-arac.v;
    if dx>0 && abs(arac.y-ego.y)<genislik/1.5 && dv>0.1
        ttc = min(ttc,dx/dv);
    end
end
risk = 100*(0.40*min(abs(ey)/(genislik/2),1) + ...
    0.35*min(abs(ego.ay)/(0.85*9.81),1) + 0.25*max(0,1-ttc/4));
end

function [min_dist, min_same_lane] = compute_vehicle_clearance(ego, surr_vehicles, params)
% Tum cevre araclara fiziksel kutu-kutu (2D) minimum mesafe ve ayni koridor tampon mesafesi
min_dist      = inf;
min_same_lane = inf;
L_tot = params.L_FC + params.L_RC;
W_tot = params.W_LC + params.W_RC;

for i = 1:length(surr_vehicles)
    veh = surr_vehicles(i);
    dx_gap = abs(veh.x - ego.x) - L_tot;
    dy_gap = abs(veh.y - ego.y) - W_tot;
    if dx_gap < 0 && dy_gap < 0
        d_box = max(dx_gap, dy_gap); % Negatif deger carpismayi gosterir
    else
        d_box = sqrt(max(0, dx_gap)^2 + max(0, dy_gap)^2);
    end
    if d_box < min_dist
        min_dist = d_box;
    end
    if abs(veh.y - ego.y) < W_tot && dx_gap < min_same_lane
        min_same_lane = dx_gap;
    end
end
if isinf(min_same_lane)
    min_same_lane = NaN;
end
end
