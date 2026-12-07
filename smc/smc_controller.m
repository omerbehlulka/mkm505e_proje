function [delta_raw, mem, info] = smc_controller(ego, ref, params, dt, mem)
% SMC_CONTROLLER YanalSMC sinifinin ortak fonksiyon arayuzu.
%   [delta_raw, mem, info] = smc_controller(ego, ref, params, dt, mem)
    if ~isfield(mem, 'smc_obj') || isempty(mem.smc_obj)
        ayar = struct( ...
            'arac_kutlesi',          params.M, ...
            'on_dingil_mesafesi',    params.LF, ...
            'arka_dingil_mesafesi',  params.LR, ...
            'ornekleme_zamani',      dt, ...
            'maks_direksiyon_acisi', params.DELTA_MAX, ...
            'min_direksiyon_acisi', -params.DELTA_MAX, ...
            'maks_direksiyon_hizi',  params.DELTA_RATE_MAX);
        if isfield(mem, 'smc_ayarlari') && isstruct(mem.smc_ayarlari)
            alanlar = fieldnames(mem.smc_ayarlari);
            for i = 1:numel(alanlar)
                ayar.(alanlar{i}) = mem.smc_ayarlari.(alanlar{i});
            end
        end
        mem.smc_obj = YanalSMC(ayar);
    end

    if isfield(mem, 'delta_applied_prev')
        ego.delta = mem.delta_applied_prev;
        mem.smc_obj.onceki_direksiyon_acisi = mem.delta_applied_prev;
    elseif ~isfield(ego, 'delta')
        ego.delta = mem.smc_obj.onceki_direksiyon_acisi;
    end

    [~, info] = mem.smc_obj.kontrol_hesapla(ego, ref.y, 0);
    delta_raw = info.delta_smc;
end
