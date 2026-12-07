% Bucle de simulación de P5 resuelta, SIN CAMBIOS: sirve para comprobar que
% nuestros módulos funcionan dentro del simulador del profesor.
function hist = simularE4(z0, p, centro, obst, dt)
    z = z0; 
    % Memorias de cada módulo
    mem_e.xh = z0(1:4);  mem_e.P = diag([1 1 0.2 1]);     % EKF (semilla)
    mem_l.Fx_prev = 0;                                    % longitudinal (jerk)
    mem_a.idx = 1;                                        % lateral (progreso)
    mem_s.latched = false;                                % emergencia (cerrojo)
    u = [0;0];                                            % comando previo

    Nmax = 40000;  k_fin = Nmax;
    t=zeros(1,Nmax); X=zeros(1,Nmax); Y=zeros(1,Nmax); PSI=zeros(1,Nmax); VX=zeros(1,Nmax);
    Xh=zeros(1,Nmax); Yh=zeros(1,Nmax); DOBS=zeros(1,Nmax); STOP=false(1,Nmax);
    for k = 1:Nmax
        % (1) SENSORES (a partir del estado verdadero y el comando previo)
        med = sensores(z, u, p, k);
        % (2) ESTIMADOR (EKF)
        [est, mem_e] = estimadorEstado(med, u, p, mem_e, dt);
        % (3) LONGITUDINAL (P3): sin líder -> control de velocidad puro
        ref.v_set = p.v_set;  ref.lead_X = est.X + 1e6;  ref.lead_vx = p.v_set;
        [Fx, mem_l] = controlLongitudinal(est, ref, p, mem_l);
        % (4) LATERAL (P4): Pure Pursuit sobre la línea central
        [delta, mem_a] = controlLateral(est, centro, p, mem_a);
        % (5) EMERGENCIA (TTC)
        [stop, mem_s] = frenadoEmergencia(est, obst, p, mem_s);
        if stop, Fx = -p.Fx_brake_max; end          % override: frenada máxima (la planta la limita al agarre, ~3300 N)
        u = [Fx; delta];
        % (6) PLANTA (P2) — avanza el estado VERDADERO
        z = pasoDinamico(z, u, p, dt);
        % Registro
        t(k)=(k-1)*dt; X(k)=z(1); Y(k)=z(2); PSI(k)=z(3); VX(k)=z(4);
        Xh(k)=est.X; Yh(k)=est.Y;
        DOBS(k)=hypot(z(1)-obst.X, z(2)-obst.Y); STOP(k)=stop;
        % Fin: parado tras disparar la emergencia
        if stop && z(4) < 0.1 && k > 50, k_fin = k; break; end
    end
    f=1:k_fin;
    hist.t=t(f); hist.X=X(f); hist.Y=Y(f); hist.psi=PSI(f); hist.vx=VX(f);
    hist.Xh=Xh(f); hist.Yh=Yh(f); hist.d_obs=DOBS(f); hist.stop=STOP(f);
end
