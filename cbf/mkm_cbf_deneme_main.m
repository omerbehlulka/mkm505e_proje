function results = mkm_cbf_deneme_main(controller_type, scenario, save_video, do_plot)
% MKM_CBF_DENEME_MAIN S1/S2/S3/S4 senaryolarini ortak SurusSimulasyonu ile calistirir.
% Kullanim:
%   results = mkm_cbf_deneme_main('LQR', 'S1', false);
%   results = mkm_cbf_deneme_main('NDI', 'S2', false);
%   results = mkm_cbf_deneme_main('SMC', 'S3', false);
%   results = mkm_cbf_deneme_main('MPC', 'S4', true);
%   results = mkm_cbf_deneme_main('NDI', 'S1', false, false);
%   results = mkm_cbf_deneme_main('LQR', false); % Eski cagrimla uyumlu (S1)
    if nargin < 1; controller_type = 'NDI'; end
    if nargin < 2; scenario = 'S1'; end
    if nargin < 3; save_video = false; end
    if nargin < 4; do_plot = true; end

    if islogical(scenario) || isnumeric(scenario)
        save_video = logical(scenario);
        scenario = 'S1';
    end

    controller_type = upper(char(controller_type));
    scenario = upper(char(scenario));
    switch scenario
        case {'REV1', 'S1', 'SENARYO1'}; s_fonk = 'senaryo1';
        case {'S2', 'SENARYO2'};         s_fonk = 'senaryo2';
        case {'S3', 'SENARYO3'};         s_fonk = 'senaryo3';
        case {'S4', 'SENARYO4'};         s_fonk = 'senaryo4';
        otherwise
            error('Bilinmeyen senaryo: %s (S1, S2, S3 veya S4 kullanin).', scenario);
    end

    senaryo = feval(s_fonk);
    sim = SurusSimulasyonu(senaryo, controller_type);
    for k = 1:sim.adim_sayisi
        sim.ilerlet(k);
    end

    results = sollama_sonucu(sim, controller_type);
    if do_plot
        disp(results.metrics);
        sollama_grafikleri(results, save_video);
    elseif save_video
        sollama_grafikleri(results, true, false);
    end
    save(sprintf('results_%s_%s.mat', controller_type, results.scenario), 'results');
end
