classdef YanalMPC < YanalKontrolUyarlayici
    methods
        function obj = YanalMPC(arac, dt)
            arac.DELTA_RATE_MAX = arac.maks_direksiyon_hizi;
            obj@YanalKontrolUyarlayici(@mpc_controller, arac, dt);
        end
    end
end
