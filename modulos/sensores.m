% MÓDULO SENSORES · P5 (GPS + IMU sin cambios)
% med = sensores(z, u, p, k)
% NUEVO: sensor de conos desde la posición real (med.conos_izq, med.conos_der).
%        Con el main del profesor coloca los conos con la pista de pistaCompartida.
function med = sensores(z, u, p, k)
% Modelo de sensores: GPS con ruido (intermitente) + IMU con ruido
    vx=z(4); vy=z(5); r=z(6); Fx=u(1); % velocidades del estado REAL y fuerza pedida

    Fx_max = (p.mu_d*p.lt + p.mu_t*p.ld)*p.m*p.g/(p.ld + p.lt); % fuerza máxima que permite el agarre de las ruedas
    Fx = max(min(Fx, Fx_max), -Fx_max); % satura la fuerza a ese máximo

    Faero=0.5*p.rho*p.Cd*p.Af*vx^2; Frod=p.fr*p.m*p.g*cos(p.theta);
    % resistencias: aerodinámica y rodadura (con la pendiente theta)
    Fpend=p.m*p.g*sin(p.theta); % componente del peso por la pendiente

    ax_true = (Fx - Faero - sign(vx)*Frod - Fpend)/p.m + vy*r; % aceleración longitudinal real (la que mediría un acelerómetro perfecto)

    % IMU
    med.acc  = ax_true + p.acc_sigma*randn; % acelerómetro: la real + ruido
    med.gyro = r + p.gyro_bias + p.gyro_sigma*randn; % giróscopo: el real + sesgo + ruido

    % GPS (1 de cada p.gps_cada pasos), salvo durante un apagón (p.gps_corte)
    t = (k-1)*p.dt; % tiempo de este paso
    en_corte = ~isempty(p.gps_corte) && t >= p.gps_corte(1) && t <= p.gps_corte(2);
    % en_corte = true si hay un apagón programado y estamos dentro de ese intervalo de tiempo
    med.hay_gps = (mod(k-1, p.gps_cada) == 0) && ~en_corte; % hay GPS 1 de cada gps_cada pasos, y solo si no hay apagón
    if med.hay_gps % si en este paso hay GPS
        med.gps_X = z(1) + p.gps_sigma*randn; % X real + ruido
        med.gps_Y = z(2) + p.gps_sigma*randn; % Y real + ruido
    else
        med.gps_X = NaN;  med.gps_Y = NaN; % sin GPS: NaN (no es un número)
    end

    % NUEVO: sensor de conos (a p.sens.dt), medido desde la posición REAL.
    % Mide si se usa la línea de los conos: p.local = true, o p.local sin
    % definir / 'auto' y controlLateral ha decidido usarla (lo guarda en
    % pistaCompartida). Los conos salen de p.sens.ci y p.sens.cd si el main los
    % define; si no (main del profesor), se colocan a los lados de la pista que
    % guardó controlLateral. Con p.sens.desde = 'estimado' no mide nada y
    % controlLateral genera los conos él mismo (modo de la ficha).
    s = struct();  if isfield(p, 'sens'), s = p.sens; end % parámetros del sensor (si los hay)
    s = completarSensor(s); % rellena los que falten con los valores por defecto
    [P, local_auto] = pistaCompartida(); % pista y decisión de controlLateral
    if isfield(p, 'local') && (islogical(p.local) || isnumeric(p.local)) % el main fija p.local a true o false
        usar = isequal(p.local, true) || isequal(p.local, 1); % el main dice true/false
    else
        usar = local_auto; % 'auto' o sin definir: lo que decidió controlLateral
    end
    if usar && strcmp(s.desde, 'real') % hay que medir conos desde la posición real
        if isfield(s, 'ci') && isfield(s, 'cd') % el main ha puesto los conos
            ci = s.ci;  cd = s.cd; % conos que define el main
        elseif size(P,1) >= 3 && k > 1 % en el primer paso aún no hay pista de esta prueba
            [ci, cd] = conosDesdePista(P, s.ancho); % un cono a cada lado de cada punto
            paso = pasoConos(P, s.sep); % cada cuántos puntos va un cono (~3,5 m)
            ci = ci(1:paso:end, :);  cd = cd(1:paso:end, :); % se queda con uno de cada paso
        else
            ci = [];  cd = []; % todavía no hay conos
        end
        med.hay_conos = false; % por defecto, en este paso no hay medida
        if ~isempty(ci) && mod(k-1, max(1, round(s.dt/p.dt))) == 0 % una vez cada 25 pasos
            pose_real.X = z(1);  pose_real.Y = z(2);  pose_real.psi = z(3); % pose REAL del coche (z), no la estimada
            [med.conos_izq, med.conos_der] = sensorConos(pose_real, ci, cd, s);
            % mide los conos desde la pose real (mismas funciones que en controlLateral)
            med.hay_conos = true; % marca que en este paso hay medida
        end
    end
end

function [izq, der] = sensorConos(est, cono_izq, cono_der, s) % mide los conos de los dos lados
    izq = medirConos(est, cono_izq, s); % conos izquierdos (azules) que ve el sensor
    der = medirConos(est, cono_der, s); % conos derechos (amarillos) que ve el sensor
end

function Z = medirConos(est, C, s)
    % 1) Pasa los conos de coordenadas globales a ejes del coche (x delante, y izquierda)
    c  = cos(est.psi);  sn = sin(est.psi); % coseno y seno del rumbo del coche
    dx = C(:,1) - est.X;   dy = C(:,2) - est.Y; % vector del coche a cada cono, en coordenadas del mapa
    xl =  c*dx + sn*dy; % xl: cuánto está el cono por delante del coche
    yl = -sn*dx + c*dy; % yl: cuánto está el cono a la izquierda del coche
    % 2) Distancia y ángulo a cada cono, como los mediría un LiDAR o una cámara
    d   = hypot(xl, yl); % distancia del coche a cada cono
    ang = atan2(yl, xl); % ángulo respecto al morro (0 = justo delante)
    % 3) Solo se ven los que están dentro del alcance y del campo de visión
    visible = d < s.rango & abs(ang) < s.fov/2; % & = 'y' elemento a elemento: a menos de 12 m y dentro de ±60°
    % 4) Algunos conos visibles no se detectan
    detectado = visible & (rand(size(d)) < s.pdet); % rand: número al azar entre 0 y 1; se detecta con probabilidad pdet (0,9)
    % 5) La medida lleva ruido en distancia y en ángulo
    n  = nnz(detectado); % nnz: cuántos conos se han detectado
    dm = d(detectado)   + s.sig_d  *randn(n,1); % distancia + ruido gaussiano (randn) de 0,10 m
    am = ang(detectado) + s.sig_ang*randn(n,1); % ángulo + ruido gaussiano de 1°
    Z  = [dm.*cos(am), dm.*sin(am)];                   % posición medida, en ejes del coche
    % vuelve de (distancia, ángulo) a (x, y)
end

% NUEVO: valores por defecto del sensor (los mismos que en controlLateral)
function s = completarSensor(s)
    d = struct('rango', 12, 'fov', 120*pi/180, 'pdet', 0.9, 'sig_d', 0.10, 'sig_ang', pi/180, ...
               'dt', 0.05, 'sep', 3.5, 'ancho', 3.0, 'desde', 'real');
    % valores por defecto: alcance 12 m, campo 120°, detección 90 %, ruido 0,10 m y 1°, 20 Hz, conos cada 3,5 m, pista de 3 m
    f = fieldnames(d); % lista de nombres: 'rango', 'fov', ...
    for i = 1:numel(f) % recorre la lista
        if ~isfield(s, f{i}), s.(f{i}) = d.(f{i}); end % si falta ese campo, copia el valor por defecto
    end
end

% ---------- NUEVO: coloca los conos a los lados (igual que en controlLateral) ----------
function [cono_izq, cono_der] = conosDesdePista(path, ancho)
    dx = gradient(path(:,1));  dy = gradient(path(:,2)); % dirección de la pista en cada punto
    Ln = hypot(dx, dy);  nx = -dy./Ln;  ny = dx./Ln;     % normal hacia la izquierda, de longitud 1
    cono_izq = [path(:,1) + (ancho/2)*nx, path(:,2) + (ancho/2)*ny]; % centro + medio ancho a la izquierda
    cono_der = [path(:,1) - (ancho/2)*nx, path(:,2) - (ancho/2)*ny]; % centro − medio ancho, a la derecha
end

% ---------- NUEVO: cada cuántos puntos de la pista se pone un cono (igual que en controlLateral) ----------
function paso = pasoConos(path, sep)
    ds   = hypot(diff([path(:,1); path(1,1)]), diff([path(:,2); path(1,2)])); % distancia entre puntos seguidos
    paso = max(1, round(sep/mean(ds))); % p. ej. 3,5 / 0,875 = 4
end
