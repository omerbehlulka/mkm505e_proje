classdef YanalLQR < YanalKontrolUyarlayici
    methods
        function obj = YanalLQR(arac, dt)
            obj@YanalKontrolUyarlayici(@lqr_controller, arac, dt);
        end
    end
end
