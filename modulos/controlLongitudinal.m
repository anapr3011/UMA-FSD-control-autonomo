% MÓDULO LONGITUDINAL · desarrollado en P1-P3 (ACC de P5 resuelta)
% [Fx, mem] = controlLongitudinal(est, ref, p, mem)
% NUEVO: perfil de velocidad limitado por adherencia, ACTIVO POR DEFECTO (el main
%        del profesor no trae mis parámetros). La pista sale de p.path o, si no
%        existe, de la que guarda controlLateral en pistaCompartida.m.
%        Con anticipación p.vp.t_prev para que el ACC con jerk limitado frene a tiempo.
%        Se apaga con p.vp.modo = 'no' (velocidad constante ref.v_set, como en P5).
% NUEVO: modo mapeo, solo si el main NO da la pista completa (path vacío). Vuelta 1:
%        velocidad limitada por lo que ve el sensor, mientras se apunta la curvatura
%        recorrida; desde la vuelta 2, perfil de velocidad hecho con esa curvatura.
%        Con la pista completa (main del profesor) no cambia nada.
% ========== FUNCIÓN PRINCIPAL (del profesor, P3/P5; lo mío va marcado con NUEVO) ==========
function [Fx, mem] = controlLongitudinal(est, ref, p, mem)
% Implementación: ACC por intervalo de tiempo constante
    vx = est.vx; % velocidad del coche (la que estima el EKF)

    % Ley ACC [controlador de alto nivel, selecciona la aceleración
    % deseada]
    d_des = p.d0 + p.h*vx; % distancia deseada (CTH)
    e_gap = (ref.lead_X - est.X) - d_des; % error de espaciado

    % NUEVO: la velocidad objetivo sale del perfil limitado por adherencia en vez
    % de ser constante (p.vp.modo = 'completo', por defecto). Si hay un coche
    % delante (prueba de ADAS), es ref.v_set, como en P3 (ACC puro).
    [v_obj, mem] = velocidadObjetivo(est, ref, p, mem);

    a_vel = p.Kv*(v_obj - vx); % modo VELOCIDAD 
    a_gap = p.Kg*e_gap + p.Kd*(ref.lead_vx - vx); % modo DISTANCIA 
    
    % conmutador (no lineal)
    a_des = min(a_vel, a_gap); % ACC: el más conservador; no pasar de v_set ni pegarse en exceso

    % De la aceleración deseada a la fuerza:  Fx = m·a_des + (compensación de resistencias), saturada, y con límite de variación (confort / jerk).
    % [controlador de bajo nivel, toma esa aceleración deseada y la
    % transforma en fuerza de tracción]
    % Prealimentación de la fuerza en base a la aceleración deseada
    % (feedforward o control anticipativo)
    Faero = 0.5*p.rho*p.Cd*p.Af*vx^2; % resistencia aerodinámica: 0,5·rho·Cd·Af·vx²
    Frod  = p.fr*p.m*p.g; % resistencia a la rodadura: fr·m·g

    Fx = p.m*a_des + Faero + sign(vx)*Frod; % fuerza = masa·aceleración + lo necesario para vencer las resistencias

    % + saturación 
    Fx = min(max(Fx, -p.Fx_brake_max), p.Fx_drive_max); % no pasa de la fuerza máxima de frenada ni de la de tracción

    if ~isfield(mem, 'Fx_prev'), mem.Fx_prev = 0; end   % NUEVO: por si la memoria llega vacía
    % NUEVO: orden de parar (ref.v_set < 0,5, como la caja de frenada de la P1, o el
    % final de una pista abierta): frenada máxima ya, sin el límite de jerk. Con el
    % perfil el coche llega a la meta a ~24 m/s; con el jerk limitado tardaría 0,7 s
    % en empezar a frenar fuerte y se pasaría de una caja de frenada de 25 m.
    if v_obj < 0.5
        Fx = -p.Fx_brake_max;  mem.Fx_prev = Fx;  return; % frena con toda la fuerza y sale
    end

    % Límite de variación de la aceleración (confort/jerk) usando la memoria 
    dFx = p.jerk_max*p.m*p.dt; % cuánto puede cambiar la fuerza, como mucho, en un paso
    Fx  = mem.Fx_prev + max(min(Fx - mem.Fx_prev, dFx), -dFx); % limita el cambio de fuerza respecto al paso anterior a ±dFx
    mem.Fx_prev = Fx; % guarda la fuerza para el paso siguiente
end

% ========== FUNCIONES AUXILIARES (todas NUEVAS, mías) ==========

% ---------- NUEVO: velocidad objetivo (constante o perfil) ----------
function [v_obj, mem] = velocidadObjetivo(est, ref, p, mem)
    v_obj = ref.v_set; % por defecto: la velocidad que pide el main (como en P5)
    % NUEVO: casos en los que se obedece a ref.v_set tal cual (como en P3/P5):
    if isfield(ref, 'lead_X') && isfield(est, 'X') && (ref.lead_X - est.X) < 1e5
        return; % hay un coche delante (lead_X a menos de 100 km): ACC puro, como en P3
    end
    if ref.v_set < 0.5, return; end                    % el main pide parar (como en la caja de frenada de P1)
    if ~isfield(est, 'X') || ~isfield(est, 'Y'), return; end  % est sin posición (como en el simulador de P3)
    vp = struct();  if isfield(p, 'vp'), vp = p.vp; end % si p trae parámetros del perfil, los usa; si no, una estructura vacía
    vp = completarPerfil(vp); % rellena los que falten con los valores por defecto
    if ~strcmp(vp.modo, 'completo'), return; end       % sin perfil: como en P3/P5
    % ¿Qué pista? La del main (p.path) o la que guardó controlLateral
    if isfield(p, 'path'), P = p.path; else, P = pistaCompartida(); end
    if size(P,1) < 3 % no hay pista completa
        [~, ~, vista] = pistaCompartida(); % NUEVO: lo que ve el sensor (solo se guarda en modo mapeo)
        if isempty(vista) && ~isfield(mem, 'mapa'), return; end % primer paso de una prueba normal: v_set, como antes
        [v_obj, mem] = velocidadMapeo(est, p, mem, vp, vista); % NUEVO: modo mapeo
        return; % en modo mapeo no se usa nada de lo de abajo
    end
    % El perfil se calcula una vez por pista y se guarda; si la pista cambia, se rehace
    if ~isfield(mem, 'vpath') || ~isequal(mem.vpath, P)
        mem.vpath = P; % guarda con qué pista se calculó el perfil
        ds_med = median(hypot(diff(P(:,1)), diff(P(:,2)))); % separación típica entre puntos de la pista
        mem.vcerrada = hypot(P(end,1)-P(1,1), P(end,2)-P(1,2)) <= 3*ds_med;   % ¿circuito o tramo abierto?
        mem.vperfil = perfilPista(P, vp, mem.vcerrada); % velocidad máxima en cada punto de la pista
        if mem.vcerrada, Q = [P; P(1,:)]; else, Q = P; end % si es un circuito, repite el primer punto al final para cerrarlo
        mem.sacum = [0; cumsum(hypot(diff(Q(:,1)), diff(Q(:,2))))];          % distancia a lo largo de la pista
        mem.s = NaN;                                   % NUEVO: el avance por la pista se inicializa abajo
    end
    [~, i_ekf] = min((P(:,1)-est.X).^2 + (P(:,2)-est.Y).^2); % el punto de la pista más cercano según el EKF
    % NUEVO: avance por la pista por odometría (metros recorridos = suma de vx·dt).
    % Sin GPS, la posición del EKF se desvía (sobre todo por el error de rumbo) y el
    % perfil frenaría para la curva equivocada; los metros recorridos casi no se
    % desvían. Solo se corrige hacia el EKF cuando el GPS lleva más de 2 s funcionando.
    Ltot = mem.sacum(end);  N = size(P,1); % longitud de la pista y número de puntos
    if isnan(mem.s) % primera vez con esta pista: se empieza donde dice el EKF
        mem.s = mem.sacum(i_ekf);  mem.t_sin = 0;  mem.t_fiable = 10; % arranca donde dice el EKF y con el GPS dado por fiable
    end
    mem.s = mem.s + max(est.vx, 0)*p.dt; % metros recorridos en este paso
    if mem.vcerrada, mem.s = mod(mem.s, Ltot); else, mem.s = min(mem.s, mem.sacum(N)); end % en un circuito da la vuelta
    if ~isfield(est, 'hay_gps') || est.hay_gps, mem.t_sin = 0; else, mem.t_sin = mem.t_sin + p.dt; end % tiempo sin GPS
    if mem.t_sin < 0.2, mem.t_fiable = mem.t_fiable + p.dt; else, mem.t_fiable = 0; end % tiempo seguido con GPS
    if mem.t_fiable > 2 % GPS fiable: se corrige poco a poco hacia la posición del EKF
        d = mem.sacum(i_ekf) - mem.s; % diferencia entre lo que dice el EKF y la odometría
        if mem.vcerrada, d = mod(d + Ltot/2, Ltot) - Ltot/2; end % la diferencia más corta, dando la vuelta
        mem.s = mem.s + 0.01*d; % corrige un 1 % en cada paso
        if mem.vcerrada, mem.s = mod(mem.s, Ltot); end % en un circuito, que siga entre 0 y la longitud de la pista
    end
    [~, i] = min(abs(mem.sacum(1:N) - mem.s)); % i: punto de la pista por el que va el coche
    % NUEVO: anticipación. Este ACC limita el jerk y tarda ~0,8 s en pasar de
    % acelerar a frenar; sin anticipar, llega tarde a las curvas y se sale.
    % Se toma la velocidad MÍNIMA del perfil en los próximos vx·t_prev metros.
    if mem.vcerrada % circuito: las distancias dan la vuelta con mod
        dist = mod(mem.sacum(1:N) - mem.sacum(i), mem.sacum(end));   % metros por delante (da la vuelta)
    else
        dist = mem.sacum(1:N) - mem.sacum(i);                        % metros por delante (sin dar la vuelta)
        dist(dist < 0) = inf;                                        % lo que queda detrás no cuenta
    end
    v_obj = min(mem.vperfil(dist <= max(est.vx, 1)*vp.t_prev)); % la más baja del perfil en los próximos vx·t_prev metros (a 8 m/s y 0,6 s: 4,8 m)
    % NUEVO: más de 1 s sin GPS -> el coche no sabe bien dónde está: va un 15 % más despacio
    if mem.t_sin > 1, v_obj = vp.f_sin_gps*v_obj; end
end

% ---------- NUEVO: valores por defecto del perfil ----------
function vp = completarPerfil(vp)
    d = struct('modo', 'completo', 'v_top', 25, 'a_lat', 12, 'a_fren', 8, 'a_acel', 6, 't_prev', 0.6, 'f_sin_gps', 0.85, ...
               'v_explora', 8, 'ds_mapa', 0.5, 'suav_mapa', 3, 'margen_mapa', 2); % valores por defecto: perfil activo, a_lat = 12 m/s², anticipación 0,6 s, 85 % sin GPS
    % NUEVO (modo mapeo): v_explora = velocidad para lo que aún no se ve (la de las prácticas, 8 m/s);
    % el mapa apunta la curvatura cada ds_mapa = 0,5 m, la suaviza en suav_mapa = 3 m
    % y mira margen_mapa = 2 m más allá de la anticipación (por si la vuelta no cuadra al metro)
    f = fieldnames(d); % lista de nombres: 'modo', 'v_top', ...
    for k = 1:numel(f) % recorre la lista
        if ~isfield(vp, f{k}), vp.(f{k}) = d.(f{k}); end % si falta ese campo, copia el valor por defecto
    end
end

% ---------- NUEVO: curvatura de la pista (1/radio) ----------
function [k, ds] = curvaturaLinea(c, cerrada)
    if cerrada % circuito: el tramo siguiente al último es el primero
        d   = circshift(c, -1, 1) - c;   ds = hypot(d(:,1), d(:,2));
        % d: vector de cada punto al siguiente (circshift desplaza la lista una posición); ds: longitud de cada tramo
        th  = atan2(d(:,2), d(:,1));                         % rumbo de cada tramo
        dth = th - circshift(th, 1);     dth = atan2(sin(dth), cos(dth));
        % dth: cuánto cambia el rumbo de un tramo al siguiente, entre −180° y 180°
        k   = dth ./ ((ds + circshift(ds, 1))/2);            % cambio de rumbo por metro
    else
        d   = diff(c, 1, 1);             ds = hypot(d(:,1), d(:,2));
        % tramo abierto: diff = diferencia entre puntos seguidos, sin dar la vuelta
        th  = atan2(d(:,2), d(:,1)); % rumbo de cada tramo
        n   = size(c,1);                 k  = zeros(n,1); % n: número de puntos; la curvatura empieza a 0
        if n > 2 % con 3 puntos o más ya se puede calcular
            dth = diff(th);              dth = atan2(sin(dth), cos(dth)); % cambio de rumbo entre tramos seguidos, entre −180° y 180°
            k(2:n-1) = dth ./ ((ds(2:end) + ds(1:end-1))/2); % curvatura de los puntos interiores
            k(1) = k(2);  k(n) = k(n-1); % los extremos copian la de su vecino
        end
    end
end

% ---------- NUEVO: perfil de velocidad limitado por adherencia ----------
% cerrada = true: circuito (las pasadas dan la vuelta). false: tramo abierto
% (recta de aceleración): no se da la vuelta y el coche se para al final.
function v = perfilPista(c, vp, cerrada)
    [k, ds] = curvaturaLinea(c, cerrada); % curvatura de cada punto y longitud de cada tramo
    v = perfilCurvatura(k, ds, vp, cerrada); % NUEVO: las pasadas van aparte para usarlas también con el mapa
end

% ---------- NUEVO: perfil a partir de la curvatura (pista completa o mapa de la vuelta 1) ----------
% k: curvatura de cada punto; ds: metros de cada tramo (uno por punto, o un solo valor si todos miden igual)
function v = perfilCurvatura(k, ds, vp, cerrada)
    if isscalar(ds), ds = ds*ones(size(k)); end % mapa: todos los tramos miden ds_mapa
    % 1) Límite en curva: v^2/R <= a_lat  ->  v <= sqrt(a_lat/|k|)
    v = min(vp.v_top, sqrt(vp.a_lat ./ max(abs(k), 1e-6)));
    % max(abs(k), 1e-6) evita dividir por 0 en las rectas; min(v_top, ...) limita la velocidad en recta
    N = numel(v); % número de puntos
    if cerrada % circuito: el final enlaza con el principio
        for pasada = 1:2 % dos pasadas, para que el límite se propague bien al dar la vuelta
            % 2) Hacia atrás: hay que poder frenar a tiempo antes de cada curva
            for i = N:-1:1
                j = mod(i, N) + 1; % el punto siguiente (después del último, el primero)
                v(i) = min(v(i), sqrt(v(j)^2 + 2*vp.a_fren*ds(i)));
                % v² = v_sig² + 2·a_fren·ds: la velocidad más alta desde la que aún se puede frenar hasta v_sig en ds metros
            end
            % 3) Hacia delante: al salir de la curva solo se acelera lo que el coche puede
            for i = 1:N
                j = mod(i-2, N) + 1; % el punto anterior (antes del primero, el último)
                v(i) = min(v(i), sqrt(v(j)^2 + 2*vp.a_acel*ds(j)));
                % v² = v_ant² + 2·a_acel·ds: lo más que se puede acelerar desde el punto anterior
            end
        end
    else
        v(N) = 0;                                      % NUEVO: tramo abierto: hay que pararse al final (caja de frenada)
        for i = N-1:-1:1                               % 2) hacia atrás, sin dar la vuelta
            v(i) = min(v(i), sqrt(v(i+1)^2 + 2*vp.a_fren*ds(i)));
            % igual que arriba, con el punto siguiente i+1
        end
        for i = 2:N                                    % 3) hacia delante, sin dar la vuelta
            v(i) = min(v(i), sqrt(v(i-1)^2 + 2*vp.a_acel*ds(i-1)));
            % igual que arriba, con el punto anterior i-1
        end
    end
end

% ---------- NUEVO: modo mapeo (el main no da la pista completa) ----------
% Vuelta 1: no se sabe cómo sigue la pista, así que la velocidad es la que permite
% frenar a tiempo para todo lo que ve el sensor (y llegar a v_explora al final de
% lo visto). Mientras, se apunta la curvatura que va haciendo el coche (giróscopo
% entre velocidad: kappa = r/vx) frente a los metros recorridos. Eso es el mapa.
% Al volver a la salida, con ese mapa se calcula el perfil de velocidad (las mismas
% pasadas que con la pista completa) y desde la vuelta 2 se usa por metros recorridos.
% Para girar no hace falta mapa: controlLateral sigue siempre la línea de los conos.
function [v_obj, mem] = velocidadMapeo(est, p, mem, vp, vista)
    vx = max(est.vx, 0); % velocidad del coche (sin valores negativos)
    if ~isfield(est, 'r'), est.r = 0; end % sin giróscopo en est: curvatura 0
    if ~isfield(mem, 'mapa') % primera llamada: se apunta la salida (donde dice el EKF)
        mem.mapa = struct('x0', est.X, 'y0', est.Y, 's', 0, 'vuelta', 1, 'ksum', zeros(0,1), ...
                          'n', zeros(0,1), 'dprev', inf, 'perfil', [], 'L', 0);
    end
    m = mem.mapa; % copia corta para escribir menos
    m.s = m.s + vx*p.dt; % metros recorridos en esta vuelta (odometría)
    if m.vuelta == 1 % vuelta 1: se apunta la curvatura en el tramo de 0,5 m en el que está el coche
        b = floor(m.s/vp.ds_mapa) + 1; % número de tramo
        if b > numel(m.n), m.ksum(b,1) = 0; m.n(b,1) = 0; end % tramo nuevo: se crea a 0
        m.ksum(b) = m.ksum(b) + est.r/max(vx, 1); % suma de curvaturas (r/vx; a menos de 1 m/s se usa 1 para no dividir por casi 0)
        m.n(b) = m.n(b) + 1; % cuántas medidas hay en ese tramo
    end
    % ¿Vuelta terminada? Pasa a menos de 4 m de la salida y empieza a alejarse
    % (justo ha pasado por el punto más cercano). Solo después de 30 m, para no
    % cerrar la vuelta nada más salir.
    d = hypot(est.X - m.x0, est.Y - m.y0); % distancia a la salida según el EKF
    cierre = m.s > 30 && d < 4 && d > m.dprev;
    if ~isempty(m.perfil) && m.s > m.L + 10, cierre = true; end % por si el EKF falla: 10 m más que la vuelta 1
    m.dprev = d; % para comparar en el paso siguiente
    if cierre % vuelta terminada
        if m.vuelta == 1 % al acabar la vuelta 1: mapa -> perfil
            n = m.n;  k = m.ksum ./ max(n, 1); % curvatura media de cada tramo
            vacio = n == 0; % tramos sin medidas (si el coche pasó muy rápido por ellos)
            if any(vacio), k(vacio) = interp1(find(~vacio), k(~vacio), find(vacio), 'linear', 'extrap'); end % se rellenan con los vecinos
            w = max(1, round(vp.suav_mapa/vp.ds_mapa)); % suavizado: media de 3 m (6 tramos)
            kk = [k(end-w+1:end); k; k(1:w)]; % se añaden los extremos dando la vuelta (es un circuito)
            kk = movmean(kk, w);  k = kk(w+1:end-w); % media móvil y se quitan los añadidos
            m.perfil = perfilCurvatura(k, vp.ds_mapa, vp, true); % mismas pasadas que con la pista completa
            m.L = m.s; % longitud de la vuelta
        end
        m.vuelta = m.vuelta + 1;  m.s = 0; % empieza la vuelta siguiente desde 0 m
    end
    if isempty(m.perfil) % vuelta 1: lo que deja frenar a tiempo lo que se ve
        v_obj = velocidadVista(vista, vx, vp); % sin mapa todavía: según lo que se ve
    else % vueltas 2 y siguientes: perfil del mapa, con anticipación y margen (como con la pista)
        g = ((1:numel(m.perfil))' - 1)*vp.ds_mapa; % metros de cada tramo desde la salida
        dist = mod(g - m.s, m.L); % metros por delante del coche (da la vuelta)
        v_obj = min(m.perfil(dist <= max(vx, 1)*vp.t_prev + vp.margen_mapa)); % la más baja de lo que viene
    end
    mem.mapa = m; % se guarda para el paso siguiente
end

% ---------- NUEVO: vuelta 1 del modo mapeo: velocidad según lo que se ve ----------
% Para cada punto visto: la velocidad máxima de su curva (v^2 = a_lat/kappa) y lo
% que se puede frenar hasta llegar a él. Al final de lo visto se supone lo peor
% razonable: hay que llegar a v_explora (8 m/s, la de las prácticas).
function v_obj = velocidadVista(vista, vx, vp)
    v_obj = vp.v_explora; % sin línea vista: despacio
    if size(vista,1) < 3, return; end % hacen falta 3 puntos para la curvatura
    [k, ds] = curvaturaLinea(vista, false); % curvatura de la línea vista (tramo abierto)
    k = movmean(k, 5); % suavizada: la línea de los conos tiene algo de ruido
    d = [0; cumsum(ds)] + hypot(vista(1,1), vista(1,2)); % metros del coche a cada punto
    vc = min(vp.v_top, sqrt(vp.a_lat ./ max(abs(k), 1e-6))); % velocidad de curva en cada punto
    vc(end) = min(vc(end), vp.v_explora); % al final de lo visto: v_explora
    d_ef = max(d - vx*vp.t_prev, 0); % se descuenta lo que se recorre antes de empezar a frenar (jerk del ACC)
    v_obj = min(sqrt(vc.^2 + 2*vp.a_fren*d_ef)); % la más alta desde la que se llega a tiempo a todos los puntos
end
