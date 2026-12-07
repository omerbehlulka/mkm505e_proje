function [delta_raw,mem,info] = lqr_controller(ego,ref,params,dt,mem)

    %% 1. Vehicle Parameters

    V = max(ego.vx,1.0);

    Cf = params.CAF_NOM;
    Cr = params.CAR_NOM;

    m  = params.M;
    Iz = params.IZ;
    lf = params.LF;
    lr = params.LR;

    D = Cr*lr - Cf*lf;

    %% 2. State Space Model

    A = [0 1 0 0;
         0 -(Cf+Cr)/(m*V) (Cf+Cr)/m D/(m*V);
         0 0 0 1;
         0 D/(Iz*V) -D/Iz -(Cf*lf^2+Cr*lr^2)/(Iz*V)];

    B = [0;
         Cf/m;
         0;
         Cf*lf/Iz];

    %% 3. Bryson Rule

    e_max = [0.30;
             1.50;
             7*pi/180;
             15*pi/180];

    Q = diag(1./e_max.^2);
    R = 1/params.DELTA_MAX^2;

    %% 4. ZOH Discretization

    E = expm([A B; zeros(1,5)]*dt);

    Ad = E(1:4,1:4);
    Bd = E(1:4,5);

    %% 5. Gain Scheduling

    K = dlqr(Ad,Bd,Q,R);

    %% 6. Error Vector

    ydot = ego.vx*sin(ego.psi) ...
         + ego.vy*cos(ego.psi);

    e = [ego.y-ref.y;
         ydot;
         ego.psi;
         ego.r];

    %% 7. LQR Control Law

    delta_raw = -K*e;

    %% 8. Diagnostic Outputs

    info.K = K;
    info.e = e;
    info.Q = Q;
    info.R = R;
    info.Vx_design = V;

    info.rho = max(abs(eig(Ad-Bd*K)));

end