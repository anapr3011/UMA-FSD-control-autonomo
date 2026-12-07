% Simula UNA VUELTA de Autocross (E3) llamando a los módulos en el orden de P5:
% sensores -> estimadorEstado -> controlLongitudinal -> controlLateral -> pasoDinamico.
% Es el mismo bucle que simularE4 de P5, pero sin obstáculo y terminando al
% completar la vuelta (o si el coche se aleja más de 10 m de la pista).
% Con p.estimador = false los controladores reciben el estado real (como en P4).
function hist = simularVuelta(z0, p, centro, dt)
    z = z0;  u = [0; 0]; % estado inicial y mandos a 0
    mem_e.xh = z0(1:4);  mem_e.P = diag([1 1 0.2 1]);     % EKF (semilla), como en P5
    mem_l.Fx_prev = 0;                                     % longitudinal (jerk)
    mem_a.idx = 1;                                         % lateral (progreso)
    usar_ekf = ~isfield(p, 'estimador') || p.estimador; % usa el EKF salvo que p.estimador = false

    Nmax = 60000;  k_fin = Nmax;  fin = false;  vuelta_ini = false;
    % Nmax: pasos máximos (60000·0,002 s = 120 s); k_fin: último paso; fin: ¿completó la vuelta?; vuelta_ini: ¿ya se alejó de la salida?
    t=zeros(1,Nmax); X=t; Y=t; VX=t; ECT=t; EST=t; DEL=t; % vectores donde se guarda el historial
    for k = 1:Nmax % un paso de simulación cada dt
        % (1) SENSORES y (2) ESTIMADOR
        med = sensores(z, u, p, k); % medidas de este paso
        if usar_ekf % con EKF:
            [est, mem_e] = estimadorEstado(med, u, p, mem_e, dt); % estado estimado
        else                                               % estado real (P4), con los conos medidos
            est.X=z(1); est.Y=z(2); est.psi=z(3); est.vx=z(4); est.vy=z(5); est.r=z(6);
            % copia el estado real z en est
            if isfield(med, 'hay_conos') % ¿sensores ha medido conos?
                est.hay_conos = med.hay_conos; % los pasa a est, igual que el EKF
                if med.hay_conos, est.conos_izq = med.conos_izq; est.conos_der = med.conos_der; end % copia los conos si en este paso hay medida
            end
        end
        % (3) LONGITUDINAL: sin líder -> control de velocidad (como en simularE4)
        ref.v_set = p.v_set;  ref.lead_X = est.X + 1e6;  ref.lead_vx = p.v_set;
        % lead_X a 1e6 m: no hay coche delante
        [Fx, mem_l] = controlLongitudinal(est, ref, p, mem_l); % fuerza de tracción o frenada
        % (4) LATERAL
        [delta, mem_a] = controlLateral(est, centro, p, mem_a); % ángulo de volante
        u = [Fx; delta]; % mandos para el simulador
        % (5) PLANTA: estado VERDADERO
        z = pasoDinamico(z, u, p, dt); % un paso del coche real
        % Registro
        t(k)=(k-1)*dt; X(k)=z(1); Y(k)=z(2); VX(k)=z(4); DEL(k)=delta;
        % guarda tiempo, posición, velocidad y volante
        ECT(k) = errorLateral(z(1), z(2), centro);         % error REAL respecto a la pista
        EST(k) = hypot(z(1)-est.X, z(2)-est.Y);             % error del estimador
        d_ini = hypot(z(1)-centro(1,1), z(2)-centro(1,2)); % distancia al punto de salida
        if ~vuelta_ini && d_ini > 10, vuelta_ini = true; end % ya se ha alejado más de 10 m: la vuelta ha empezado
        if vuelta_ini && d_ini < 2 && k > 100, k_fin = k; fin = true; break; end % vuelve a estar a menos de 2 m de la salida: vuelta completa
        if abs(ECT(k)) > 10, k_fin = k; break; end % se ha salido más de 10 m de la pista: termina
    end
    f = 1:k_fin; % pasos simulados
    hist.t=t(f); hist.X=X(f); hist.Y=Y(f); hist.vx=VX(f); hist.ect=ECT(f);
    % devuelve el historial en la estructura hist
    hist.err_est=EST(f); hist.delta=DEL(f); hist.fin=fin;
    % fin = true si completó la vuelta
end
