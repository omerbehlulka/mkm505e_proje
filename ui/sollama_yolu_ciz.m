function sollama_yolu_ciz(tutucu,yol)
% Planlayicinin o ana kadar urettigi filtreli serit referansi.
set(tutucu.h_2d_ref,'XData',yol(:,1),'YData',yol(:,2));
set(tutucu.h_3d_ref,'XData',yol(:,1),'YData',yol(:,2),'ZData',0.03*ones(size(yol,1),1));
end
