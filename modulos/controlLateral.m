% MÓDULO LATERAL · desarrollado en P4

% Recibe donde está el coche (est) y la pista (path), y devuelve cuánto girar el volante (delta).

% [delta, mem] = controlLateral(est, path, p, mem)
%   p.ley   = 'pp' (Pure Pursuit, igual que P4) | 'stanley'           (NUEVO)
%   p.local = 'auto' (por defecto) | false (línea central completa) | true (sensor de conos) (NUEVO)
%   p.sens  = parámetros del sensor de conos, de la línea local y de la odometría (NUEVO)
%  completarParametros rellena tus parámetros si no existen. El main del profesor
%  no los trae, así que los valores por defecto son la configuración de la
%  competición: Pure Pursuit, línea de los conos con odometría (si la pista es
%  un circuito sin cruces) y la pista compartida con controlLongitudinal.
%  NUEVO (modo mapeo): si el main no pasa la pista (path vacío o con menos de 3
%  puntos), el coche solo puede seguir la línea de los conos, y la guarda en
%  pistaCompartida para que controlLongitudinal sepa hasta dónde ve.

% ========== FUNCIÓN PRINCIPAL (del profesor, P4; lo mío va marcado con NUEVO) ==========
function [delta, mem] = controlLateral(est, path, p, mem)
% Implementación: Pure Pursuit 
% mem.idx = índice del último punto objetivo (progreso sobre el camino).
    p = completarParametros(p);       % NUEVO: valores por defecto si p no trae los parámetros nuevos
    if ~isfield(mem, 'idx'), mem.idx = 1; end % si mem no tiene idx, creala con el valor de 1    
    % mem:memoria del controlador: lo que recuerda de una llamada a la siguiente. mem.idx es el punto de la pista por el que iba.
    x = est.X;  y = est.Y;  psi = est.psi;  vx = est.vx; % posición (x, y), rumbo (psi) y velocidad (vx) que da el estimador (EKF)
    if ~isfield(est, 'r'), est.r = 0; end              % NUEVO
    %est.r es la velocidad de giro que mide el giróscopo. Si no recibe ese dato -> vale 0 y no da error.
    L  = p.ld + p.lt; % batalla: distancia entre los dos ejes [m]
    Ld = p.Ld0 + p.kLd*max(vx,0); % distancia de anticipación
    % Así leemos la posición (x, y), el rumbo (psi) y la velocidad (vx), y calcula Ld (lo lejos que mira Pure Pursuit).

    % NUEVO: guarda la pista que nos pasa el main para que controlLongitudinal
    % pueda calcular el perfil de velocidad (él no recibe la pista). Ver pistaCompartida.m.
    pistaCompartida(path);
    sin_pista = size(path,1) < 3; % NUEVO: el main no da la pista completa (modo mapeo)
    path_main = path;             % NUEVO: la pista tal como llega del main (path se sustituye abajo por la línea vista)

    % NUEVO: p.local = 'auto' (por defecto). Decide una sola vez, mirando la pista:
    %   - circuito cerrado y sin cruces (autocross, trackdrive) -> línea de los conos
    %   - recta abierta (aceleración) o pista en 8 (skidpad)    -> pista completa, como en P4
    % En un 8 los conos de los dos círculos se mezclan en el cruce y Delaunay los uniría mal.
    if ~islogical(p.local) && ~isnumeric(p.local) % p.local no es true/false: es el texto 'auto'
        if ~isfield(mem, 'local_auto'), mem.local_auto = esCircuitoSimple(path); end
        % la primera vez mira si la pista es un circuito sin cruces y lo guarda en mem.local_auto (true o false)
        p.local = mem.local_auto; % a partir de aquí p.local ya es true o false
    end
    if sin_pista, p.local = true; end % NUEVO: sin pista completa solo se puede seguir lo que ven los conos
    % NUEVO: guarda también si se usa la línea de los conos, para que sensores sepa
    % si tiene que medirlos desde la posición real (con el main del profesor no hay
    % otra forma de decírselo).
    pistaCompartida(path, isequal(p.local, true) || isequal(p.local, 1));

    % NUEVO: pose de odometría (cuanto se ha movido, usando solo vx y giróscopo, sin GPS) para la línea local
    % Para qué sirve: si el GPS falla, la línea vista por el sensor sigue bien colocada respecto al coche.
    % NUEVO: la odometría solo se usa si los conos se midieron desde la posición
    % REAL (p.sens.desde = 'real' y sensores los manda en est). En el modo de la
    % ficha ('estimado') los conos ya vienen medidos desde la pose del EKF, y
    % colocarlos con otra pose (la de odometría) mezclaría dos marcos.
    usar_odo = p.local && p.sens.odo && strcmp(p.sens.desde, 'real') && isfield(est, 'hay_conos');
    % usar_odo vale true solo si se cumplen las 4 condiciones a la vez (&& = 'y')
    if usar_odo % Si usas la línea de los conos medida desde la posición real y has activado la odometría
        if ~isfield(mem, 'odo') % ¿es la primera vez? (mem todavía no tiene odo)
            mem.odo = [x, y, psi]; %mem todavía no tiene el campo odo, así que se copia la pose del EKF. Es como poner el cuentakilómetros a cero.
            %          ↑   ↑    ↑
            %     odo(1) odo(2) odo(3)    
        else % En las llamadas siguientes se suma lo que se ha movido el coche en un paso dt
            mem.odo = mem.odo + [vx*cos(mem.odo(3)), vx*sin(mem.odo(3)), est.r]*p.dt;
            % avance en X = vx·cos(psi)·dt, en Y = vx·sin(psi)·dt; el rumbo cambia r·dt (giróscopo)
        end
        x = mem.odo(1);  % sustituye la pose del EKF por la de odometría. A partir de aquí, todo lo que viene debajo (colocar la línea, Pure Pursuit, Stanley) usa esta pose.
        y = mem.odo(2); % Y del coche en metros
        psi = mem.odo(3); %mem.odo(3) es el rumbo psi, hacia dónde mira el coche (en radianes).
 
    end
    mem.pose = [x, y, psi];    % pose con la que se guarda y donde se coloca la líneaDelSensor: la de la odometría si está activada, o la del EKF si no

    
    % NUEVO: ¿la pista completa es un circuito cerrado? (el último punto está cerca del primero)
    % En un circuito, al llegar al final se vuelve al principio. En una recta abierta
    % (aceleración) no: si no, Pure Pursuit buscaría el objetivo detrás del coche.
    % Se mira en cada llamada, así sirve también si el main cambia de pista.
    if sin_pista
        cerrada = false; % NUEVO: sin pista no hay circuito que cerrar (solo la línea vista)
    else
        cerrada = hypot(path(end,1)-path(1,1), path(end,2)-path(1,2)) <= 3*median(hypot(diff(path(:,1)), diff(path(:,2)))); % antes era siempre true (como en P4)
    end
    % NUEVO: con p.local, la referencia es la línea que reconstruye el sensor
    if ~isfield(mem, 'delta_prev'), mem.delta_prev = 0; end % la primera vez, el volante anterior es 0
    if p.local %seguía la pista completa y ahora la línea que ve el sensor
        [path, mem] = lineaDelSensor(est, path, p, mem); %devuelve solo los metros 
        % de línea central que el coche "ve" con los conos. 
        cerrada = false; %esa línea no es un circuito cerrado
        if sin_pista % NUEVO (modo mapeo): guarda lo que se ve, en ejes del coche, para el perfil de velocidad
            c = cos(mem.pose(3));  sn = sin(mem.pose(3)); % coseno y seno del rumbo del coche
            dx = path(:,1) - mem.pose(1);  dy = path(:,2) - mem.pose(2); % del coche a cada punto de la línea
            vista = [c*dx + sn*dy, -sn*dx + c*dy]; % x: cuánto está por delante, y: cuánto a la izquierda
            vista = vista(vista(:,1) > -1, :); % solo lo que está por delante (la cola de 6 m queda detrás)
            pistaCompartida(path_main, true, vista); % la guarda junto a la pista (vacía) y el modo local
        end
        %Si aún no hay al menos 2 puntos, repite anterior.
        if size(path,1) < 2
            delta = mem.delta_prev;  return; % sale de la función con el volante anterior
        end
    end
    %Con p.local = false no hace nada: el coche sigue la pista completa, como en P4.


    if strcmp(p.ley, 'pp') % strcmp compara dos textos: ¿la ley elegida es Pure Pursuit ('pp')?
        % ----- PURE PURSUIT (del profesor, P4/P5) -----
        % Busca un punto del camino a distancia Ld y gira lo justo para llegar a él describiendo un arco:
        [tx, ty, mem.idx] = buscarPuntoAdelante(path, x, y, Ld, mem.idx, cerrada);
        % tx, ty: punto objetivo, a distancia Ld; mem.idx: por qué punto de la pista va
        Ld = min(Ld, max(hypot(tx-x, ty-y), 0.5));   % NUEVO: si la línea vista se 
        % acaba antes de Ld, uso la distancia real al último punto (mínimo 0,5 m).

        % Geometría Pure Pursuit
        alpha = atan2(ty - y, tx - x) - psi; % ángulo  entre el morro del coche y el punto objetivo
        alpha = atan2(sin(alpha), cos(alpha)); % normaliza a [-pi, pi]
        delta = atan2(2*L*sin(alpha), Ld); % relación de Pure Pursuit
   
    
    else %p.ley = 'stanley'
        % ----- STANLEY (NUEVO) ----- Mide dos errores en el eje DELANTERO
        % e_psi: diferencia entre el rumbo de la pista y el del coche(hacia donde va cada uno)
        % e_ct: distancia lateral del eje delantero a la pista.
        xd = x + p.ld*cos(psi);  yd = y + p.ld*sin(psi);% Calcula la posición del eje delantero.
        % Stanley mide los errores ahí, no en el centro de gravedad(x,y). 
        % Avanza p.ld (dist cdg al eje delantero) en la dirección en la que mira el coche.
       
        [e_ct, tang] = errorEnEjeDelantero(path, xd, yd, cerrada);  % devuelve:
        % tang: Es el ángulo del tramo entre el punto más cercano al eje delantero y el siguiente.
        % e_ct: a qué distancia lateral está el eje delantero de la pista, con signo. 
                % Positivo si el coche está a la izq de la pista y negativo  a la derecha.
        
        e_psi = tang - psi; % error de rumbo: hacia dónde va la pista menos hacia dónde mira el coche.  
        e_psi = atan2(sin(e_psi), cos(e_psi)); %deja el ángulo entre −180° y 180°
        delta = e_psi - atan2(p.k_st*e_ct, p.k_soft + max(vx,0)); %ley stanley
        %En completarParametros: k_st = 2,5 marca la agresividad y k_soft = 1 evita dividir
        %por cero cuando el coche va parado. A más velocidad, el segundo término corrige más suave.

        % NUEVO (opcional, p.k_ff = 1): prealimentación de curvatura. Stanley solo
        % corrige errores; en una curva rápida primero tiene que aparecer el error.
        % Este término gira desde el principio lo que pide la curva:
        %   atan(L·kappa) (geometría) + Kus·vx^2·kappa (subviraje del modelo de P2)
        if p.k_ff ~= 0 % ~= significa 'distinto de': solo si la prealimentación está activada
            kap = curvaturaEn(path, xd, yd, p.k_base, cerrada); % curvatura de la pista (1/radio) a la altura del eje delantero
            Kus = p.m/L*(p.lt/p.Cad - p.ld/p.Cat);           % gradiente de subviraje [rad/(m/s^2)]
            delta = delta + p.k_ff*(atan(L*kap) + Kus*vx^2*kap); % suma el giro que pide la curva al de Stanley
        end
    end
    delta = max(min(delta, p.delta_max), -p.delta_max); %satura el volante a ±delta_max
    mem.delta_prev = delta; %guarda el último volante en mem.delta_prev
end

% ========== FUNCIONES AUXILIARES ==========

% ---------- NUEVO: monta la línea que ve el sensor:  pide los conos,
% construye la línea local, la pasa a coordenadas globales y la une a la anterior ----------
function [linea, mem] = lineaDelSensor(est, path, p, mem)% recibe en orden: 
% estado del coche(conos medidos), pista competa, parámetros, memoria del controlador lateral
    
    if ~isfield(mem, 'n')% Si la memoria todavía no tiene n(contador que se crea aquí mismo, así que solo se cumple en la 1era llamada)
        if size(path,1) >= 3 % NUEVO: sin pista (modo mapeo) no se pueden colocar conos aquí; llegan de sensores
        [ci, cd] = conosDesdePista(path, p.sens.ancho);% Coloca un cono a cada lado de cada punto de la pista
        % ci : conos izquierdos . cd : derechos .
       
        paso = pasoConos(path, p.sens.sep);% Un cono en cada punto sería irreal,calcula cada cuántos puntos poner un cono para que queden a unos 3,5 m (sep)
        mem.cono_izq = ci(1:paso:end, :);  mem.cono_der = cd(1:paso:end, :); %Se queda con uno de cada 4(paso) conos y los guarda en memoria para no recalcularlos.
        else
            mem.cono_izq = zeros(0,2);  mem.cono_der = zeros(0,2); % NUEVO: ningún cono propio
        end
        mem.linea = zeros(0,2);  %la línea que ve el coche. Al principio está vacía: zeros.
        mem.n = 0; %pone el contador de llamadas a 0.
        mem.nsens = max(1, round(p.sens.dt/p.dt)); %cada cuántos pasos de simulación mide el sensor.
        %El sensor mide cada 0,05 s (p.sens.dt) y la simulación avanza cada 0,002 s (p.dt): 0,05 / 0,002 = 25.
        % Es decir, el sensor mide una vez cada 25 pasos (20 veces por segundo).
    end
    hay = false; %indica si en este paso hay una medida nueva de conos.

    if strcmp(p.sens.desde, 'real') && isfield(est, 'hay_conos')
    % ¿modo 'real' y además sensores ha mandado conos dentro de est?
        % NUEVO: medidas que llegan de 'sensores' (tomadas desde la pose real)
        if est.hay_conos % ¿en este paso hubo medida? (solo 1 de cada 25 pasos)
            izq = est.conos_izq;  der = est.conos_der;  hay = true; % coge los conos que llegan en est y marca que hay medida
        end

    elseif mod(mem.n, mem.nsens) == 0
    % mod = resto de la división: se cumple con n = 0, 25, 50... (una vez cada 25 pasos)
        %Se generan dentro de la función lateral con 'est'
        % (también se usa si 'sensores' no envía conos, p. ej. con el del profesor)
        [izq, der] = sensorConos(est, mem.cono_izq, mem.cono_der, p.sens);  hay = true;
        % simula el sensor desde la pose de est; devuelve los conos vistos, en ejes del coche
    end
    
    if hay % solo si hay medida nueva; si no, se reutiliza la línea anterior
        loc = lineaCentralLocal(izq, der, p.sens);              % ejes del coche
        % loc: puntos (x, y) de la línea central en ejes del coche (x hacia delante, y a la izquierda)
        if size(loc,1) >= 2 % hacen falta al menos 2 puntos para que haya línea
            x = mem.pose(1);  y = mem.pose(2);  c = cos(mem.pose(3));  sn = sin(mem.pose(3));
            % pose del coche guardada en controlLateral (odometría o EKF); c y sn = coseno y seno del rumbo
            nueva = [x + c*loc(:,1) - sn*loc(:,2), y + sn*loc(:,1) + c*loc(:,2)];
            % gira la línea con el rumbo y la desplaza a donde está el coche: de ejes del coche a coordenadas del mapa
            mem.linea = unirCola(mem.linea, nueva, p.sens.cola);
            % le pega por detrás los últimos 6 m (cola) de la línea anterior y la guarda en memoria
        end
    end
    mem.n = mem.n + 1; % suma 1 al contador de llamadas
    linea = mem.linea; % devuelve la línea guardada (en coordenadas del mapa)
end

% ---------- DEL PROFESOR (P4), con la rama 'else' NUEVA para líneas abiertas ----------
function [tx, ty, idx] = buscarPuntoAdelante(path, x, y, Ld, idx, cerrada)
% Devuelve el punto objetivo y el índice actualizado.
    N = size(path,1); % número de puntos de la pista

    d2 = (path(:,1)-x).^2 + (path(:,2)-y).^2; % en caso de desvio, reanclar el indice al punto más cercano
    [~, icerca] = min(d2); % icerca: el punto de la pista más cercano al coche
    idx = icerca; % empieza a buscar desde ese punto

    if cerrada % pista completa (circuito cerrado)
        for step = 0:N % avanza por el path hasta acumular Ld
            j = mod(idx-1+step, N) + 1; % siguiente punto; mod hace que después del último vuelva al primero
            if hypot(path(j,1)-x, path(j,2)-y) >= Ld % ¿este punto está a Ld o más del coche?
                tx = path(j,1);  ty = path(j,2);  idx = j;  return; % ese es el objetivo: lo devuelve y sale de la función
            end
        end
        j = mod(idx-1+round(N/10), N) + 1; % si ningún punto está tan lejos, usa el más adelantado disponible
    else
        % NUEVO: en una línea abierta no se da la vuelta; si no hay ningún
        % punto a distancia Ld, se usa el último punto visto
        j = find(hypot(path(idx:end,1)-x, path(idx:end,2)-y) >= Ld, 1) + idx - 1;
        % find(..., 1): el primer punto, desde idx, que está a Ld o más; + idx - 1 lo pasa a la posición en toda la línea
        if isempty(j), j = N; end % si no hay ninguno, usa el último punto visto
    end
    tx = path(j,1);  ty = path(j,2);  idx = j; % devuelve el punto objetivo y su índice
end

% ---------- NUEVO: errores de Stanley en el eje delantero (fórmula de errorLateral de P4) ----------
function [e_ct, tang] = errorEnEjeDelantero(path, x, y, cerrada)
    N = size(path,1); % número de puntos de la línea
    d2 = (path(:,1)-x).^2 + (path(:,2)-y).^2; % distancia al cuadrado de cada punto al eje delantero
    [~,i] = min(d2); % i: el punto más cercano
    if cerrada % en un circuito, el siguiente del último es el primero
        j = mod(i, N) + 1; % j: el punto siguiente a i
    else
        i = min(i, N-1);  j = i + 1;                  % en una línea abierta no hay punto tras el último
    end
    tang = atan2(path(j,2)-path(i,2), path(j,1)-path(i,1)); % tang: dirección de la pista en el tramo de i a j
    dx = x-path(i,1); dy = y-path(i,2); % vector que va del punto de la pista al eje delantero
    e_ct = -sin(tang)*dx + cos(tang)*dy;              % e>0 a la izq de la trayectoria
    % proyecta ese vector sobre la dirección 'a la izquierda de la pista' (−sin, cos): queda solo la distancia lateral
end

% ---------- NUEVO: el sensor de conos ----------
function [izq, der] = sensorConos(est, cono_izq, cono_der, s)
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

% ---------- NUEVO: línea central con la triangulación de Delaunay ----------
function [L, P, T] = lineaCentralLocal(izq, der, s)
    L = zeros(0,2);  T = zeros(0,3); % salidas vacías, por si hay que salir antes
    P = [izq; der]; % todos los conos juntos: primero los izquierdos y después los derechos
    ni = size(izq,1);  nd = size(der,1); % cuántos conos hay de cada lado
    if ni < 1 || nd < 1 || ni + nd < 3, return; end    % hacen falta conos de los dos lados
    lado = [zeros(ni,1); ones(nd,1)];                  % 0 = izquierda (azul), 1 = derecha (amarillo)
    % 1) Triangulación de todos los conos detectados
    DT = delaunayTriangulation(P); % une todos los conos en triángulos sin cruces
    T  = DT.ConnectivityList; % T: los 3 conos de cada triángulo (solo para dibujar)
    if isempty(T), return; end % si no hay triángulos, no hay línea
    % 2) Aristas que unen un cono de cada lado y no son demasiado largas: cruzan la pista
    E   = edges(DT); % E: todos los lados de los triángulos (cada fila, un par de conos)
    lon = hypot(P(E(:,1),1)-P(E(:,2),1), P(E(:,1),2)-P(E(:,2),2)); % longitud de cada lado
    ok  = lado(E(:,1)) ~= lado(E(:,2)) & lon < s.lmax*s.ancho;
    % ok = true si une un cono azul con uno amarillo (lados distintos) y mide menos de lmax·ancho = 2·3 = 6 m
    % 3) Sus puntos medios están sobre la línea central
    M = (P(E(ok,1),:) + P(E(ok,2),:))/2; % punto medio de cada lado que cruza la pista
    n = size(M,1); % cuántos puntos medios hay
    if n < 2, return; end % con menos de 2 no hay línea
    % 4) Se ordenan encadenando el vecino más cercano, empezando por el más próximo al coche
    libre = true(n,1);  orden = zeros(n,1); % libre: puntos aún sin usar; orden: en qué orden se recorren
    [~, i] = min(hypot(M(:,1), M(:,2))); % el más cercano al coche (en sus ejes el coche está en (0, 0))
    orden(1) = i;  libre(i) = false;  m = 1; % es el primero de la línea; m cuenta cuántos puntos llevamos
    while any(libre) % mientras quede algún punto sin usar
        d = hypot(M(:,1)-M(i,1), M(:,2)-M(i,2));  d(~libre) = inf;
        % distancia del punto actual a todos; los ya usados se ponen a infinito para no repetirlos
        [dmin, j] = min(d); % el vecino libre más cercano
        if dmin > s.salto, break; end % si está a más de 5 m (salto), la línea se corta aquí
        m = m + 1;  orden(m) = j;  libre(j) = false;  i = j; % lo añade a la línea y pasa a él
    end
    L = M(orden(1:m), :); % la línea: los puntos medios en orden
    % 5) Suavizado (media móvil de 3 puntos) para atenuar el ruido
    if s.suav > 1 && size(L,1) >= 3 % suav = 3: media de 3 puntos
        Ls = L;  Ls(2:end-1,:) = (L(1:end-2,:) + L(2:end-1,:) + L(3:end,:))/3;  L = Ls;
        % cada punto interior pasa a ser la media de él y sus dos vecinos
    end
    % 6) Remuestreo a paso fijo, para que la línea tenga puntos cada s.ds metros
    if s.ds > 0 % ds = 0,5 m
        sa   = [0; cumsum(hypot(diff(L(:,1)), diff(L(:,2))))]; % distancia recorrida hasta cada punto (cumsum = suma acumulada)
        keep = [true; diff(sa) > 1e-6];  L = L(keep,:);  sa = sa(keep); % quita los puntos repetidos (los que no avanzan nada)
        if size(L,1) >= 2 % hacen falta 2 puntos para repartir la línea
            sq = (0:s.ds:sa(end))'; % distancias donde se quieren puntos: 0; 0,5; 1; ...
            if sa(end) - sq(end) > 1e-9, sq = [sq; sa(end)]; end % añade el último punto si no ha caído justo
            L = [interp1(sa, L(:,1), sq), interp1(sa, L(:,2), sq)]; % interp1 calcula x e y en esas distancias
        end
    end
end

% ---------- NUEVO: recuerda los últimos metros de línea ya vista ----------
function linea = unirCola(vieja, nueva, cola)
    linea = nueva; % si no se puede enlazar, se devuelve solo la nueva
    if cola <= 0 || size(vieja,1) < 2, return; end % sin memoria o sin línea anterior: solo la nueva
    [dmin, k] = min(hypot(vieja(:,1)-nueva(1,1), vieja(:,2)-nueva(1,2)));
    % k: punto de la línea vieja más cercano al principio de la nueva; dmin: a qué distancia está
    if dmin > 3 || k < 2, return; end                  % la línea nueva no enlaza con la anterior
    tail = vieja(1:k-1, :);                            % puntos anteriores al inicio de la nueva
    seg  = hypot(diff(tail(:,1)), diff(tail(:,2))); % longitud de cada tramo de la cola
    sa   = [flipud(cumsum(flipud(seg))); 0];           % distancia de cada punto al final de la cola
    linea = [tail(sa <= cola, :); nueva]; % se queda con los puntos a 6 m o menos (cola) y les pone detrás la nueva
end

% ---------- NUEVO: coloca los conos a los lados (misma fórmula que generarPista de P4/P5) ----------
function [cono_izq, cono_der] = conosDesdePista(path, ancho)
    dx = gradient(path(:,1));  dy = gradient(path(:,2)); % dirección de la pista en cada punto
    Ln = hypot(dx, dy);  nx = -dy./Ln;  ny = dx./Ln;
    % (nx, ny): la dirección de la pista girada 90° a la izquierda y de longitud 1
    cono_izq = [path(:,1) + (ancho/2)*nx, path(:,2) + (ancho/2)*ny]; % conos izquierdos: centro + medio ancho (1,5 m) hacia la izquierda
    cono_der = [path(:,1) - (ancho/2)*nx, path(:,2) - (ancho/2)*ny]; % conos derechos: centro − medio ancho, hacia la derecha
end

% ---------- NUEVO (mío): cada cuántos puntos de la pista se pone un cono ----------
function paso = pasoConos(path, sep)
    ds   = hypot(diff([path(:,1); path(1,1)]), diff([path(:,2); path(1,2)]));
    % distancia entre puntos seguidos (incluye la del último al primero)
    paso = max(1, round(sep/mean(ds))); % p. ej. 3,5 / 0,875 = 4: un cono cada 4 puntos
end

% ---------- NUEVO: curvatura de la línea cerca de (x, y), medida sobre ~base metros ----------
% Con 3 puntos seguidos de la línea local (cada 0,5 m) la curvatura sale con
% mucho ruido; tomando puntos separados ~2,5 m sale estable.
function kap = curvaturaEn(path, x, y, base, cerrada)
    N = size(path,1);  kap = 0; % curvatura 0 si no hay puntos suficientes
    if N < 3, return; end % con menos de 3 puntos no hay curvatura
    [~, i] = min((path(:,1)-x).^2 + (path(:,2)-y).^2); % i: el punto de la línea más cercano a (x, y)
    ds = mean(hypot(diff(path(:,1)), diff(path(:,2)))); % separación media entre puntos de la línea
    w  = max(1, round(base/ds));                         % puntos a cada lado
    if cerrada % circuito: los índices dan la vuelta con mod
        a = path(mod(i-1-w, N)+1, :);  b = path(i, :);  c = path(mod(i-1+w, N)+1, :);
        % a: w puntos antes, b: el punto, c: w puntos después
    else
        w = min(w, floor((N-1)/2));  i = min(max(i, w+1), N-w);
        % línea abierta: que a y c no se salgan de la línea
        a = path(i-w, :);  b = path(i, :);  c = path(i+w, :); % igual que arriba, pero sin dar la vuelta
    end
    t1 = atan2(b(2)-a(2), b(1)-a(1));  t2 = atan2(c(2)-b(2), c(1)-b(1));
    % t1, t2: rumbo de los tramos a→b y b→c
    dth = atan2(sin(t2-t1), cos(t2-t1));                 % cambio de rumbo entre los dos tramos
    kap = dth / max(1e-6, (hypot(b(1)-a(1), b(2)-a(2)) + hypot(c(1)-b(1), c(2)-b(2)))/2);
    % curvatura = cambio de rumbo / longitud media de los tramos (1/radio)
end

% ---------- NUEVO: ¿la pista es un circuito cerrado y sin cruces? ----------
% Cerrado: el último punto está cerca del primero. Sin cruces: al recorrerlo
% entero el rumbo da una vuelta completa (±360°). Un 8 da 0° (una vuelta a
% cada lado) y una recta no se cierra.
function ok = esCircuitoSimple(path)
    ok = false; % por defecto: no
    N = size(path,1); % número de puntos
    if N < 10, return; end % con muy pocos puntos no se decide
    ds = hypot(diff(path(:,1)), diff(path(:,2))); % distancia entre puntos seguidos
    cierre = hypot(path(end,1)-path(1,1), path(end,2)-path(1,2)); % distancia del último punto al primero
    if cierre > 3*median(ds), return; end                  % no se cierra: recta o tramo abierto
    c   = [path; path(1,:)]; % repite el primer punto al final para cerrar el circuito
    th  = atan2(diff(c(:,2)), diff(c(:,1)));               % rumbo de cada tramo
    dth = diff([th; th(1)]);  dth = atan2(sin(dth), cos(dth)); % giro entre tramos seguidos, entre −π y π
    ok  = abs(abs(sum(dth)) - 2*pi) < 1;                    % una sola vuelta completa
end

% ---------- NUEVO: parámetros por defecto (si el script central no los define) ----------
function p = completarParametros(p)
    if ~isfield(p, 'ley'),    p.ley = 'pp';    end      % 'pp' o 'stanley'
    if ~isfield(p, 'local'),  p.local = 'auto'; end     % 'auto' = conos si es un circuito sin cruces (ver arriba)
    if ~isfield(p, 'k_st'),   p.k_st = 2.5;    end % Stanley: agresividad de la corrección lateral
    if ~isfield(p, 'k_soft'), p.k_soft = 1.0;  end % Stanley: evita dividir por casi 0 a baja velocidad [m/s]
    if ~isfield(p, 'k_ff'),   p.k_ff = 1;      end      % Stanley: 1 = con prealimentación de curvatura
    if ~isfield(p, 'k_base'), p.k_base = 2.5;  end      % base para medir la curvatura [m]
    if ~isfield(p, 'sens'),   p.sens = struct(); end % si no hay p.sens, crea una estructura vacía
    d = struct('rango', 12, 'fov', 120*pi/180, 'pdet', 0.9, 'sig_d', 0.10, 'sig_ang', pi/180, ...
               'dt', 0.05, 'sep', 3.5, 'ancho', 3.0, 'lmax', 2.0, 'salto', 5.0, 'suav', 3, ...
               'ds', 0.5, 'cola', 6.0, 'desde', 'real', 'odo', true);
               % d: valores por defecto del sensor, de la línea local y de la odometría
    f = fieldnames(d); % lista de nombres: 'rango', 'fov', 'pdet', ...
    for i = 1:numel(f) % recorre la lista
        if ~isfield(p.sens, f{i}), p.sens.(f{i}) = d.(f{i}); end % si falta ese campo, copia el valor por defecto. p.sens.(f{i}) = campo con nombre variable
    end
end
