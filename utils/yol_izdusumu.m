function [hedef_nokta, egrilik] = yol_izdusumu(x, y, referans_yol)
    % YOL_IZDUSUMU Yol matrisi veya skaler serit hedefine gore izdusum noktasini bulur.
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
