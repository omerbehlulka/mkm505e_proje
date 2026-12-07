classdef YanalNDI < YanalKontrolUyarlayici
    methods
        function obj = YanalNDI(arac, dt)
            obj@YanalKontrolUyarlayici(@ndi_controller, arac, dt);
        end
    end
end
