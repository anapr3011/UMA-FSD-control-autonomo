%  ARCHIVO NUEVO, no existe en las prácticas.
% Comparte la pista entre controlLateral y controlLongitudinal SIN cambiar
% lo del profesor.
%
% Por qué hace falta: el perfil de velocidad está en controlLongitudinal, pero
% ese módulo no recibe la pista; solo controlLateral la recibe (argumento path).
% El main del profesor no define p.path, así que controlLateral la guarda aquí
% en cada llamada y controlLongitudinal la lee.
%
%   pistaCompartida(path)       -> guarda la pista (lo hace controlLateral)
%   P = pistaCompartida()       -> devuelve la última pista guardada ([] si no hay)
%   pistaCompartida(path, local)  -> además guarda si controlLateral usa la línea
%                                    de los conos (true/false)
%   [P, local] = pistaCompartida() -> devuelve las dos cosas (lo usa sensores para
%                                    saber si tiene que medir conos)
%   pistaCompartida(path, local, vista) -> NUEVO (modo mapeo): además guarda la
%                                    línea que ve el sensor, en ejes del coche
%   [P, local, vista] = pistaCompartida() -> la devuelve (lo usa controlLongitudinal
%                                    cuando no le llega la pista completa)
%
% Usa una variable persistent: MATLAB la conserva entre llamadas a esta función
% mientras no se haga "clear all" o "clear pistaCompartida".
% controlLongitudinal compara la pista con la que usó para su perfil y lo
% recalcula si cambia, así que pasar de una prueba a otra no da problemas.
function [P, local, vista] = pistaCompartida(path_nuevo, local_nuevo, vista_nuevo) % los tres son opcionales: con ellos guarda, sin ellos solo lee
    persistent pista usar_local linea_vista % variables que MATLAB conserva entre llamadas a esta función
    if isempty(usar_local), usar_local = false; end % al principio: sin línea de conos
    if isempty(linea_vista), linea_vista = zeros(0,2); end % NUEVO: al principio no se ve nada
    if nargin >= 1 % nargin = cuántos argumentos se han pasado: si llega la pista, se guarda
        pista = path_nuevo;      % guardar (copiar una matriz en MATLAB no la duplica si no cambia)
    end
    if nargin >= 2 % NUEVO: si llega también local, se guarda (lo hace controlLateral)
        usar_local = local_nuevo; % true si controlLateral sigue la línea de los conos
    end
    if nargin >= 3 % NUEVO: si llega la línea vista (modo mapeo), se guarda (lo hace controlLateral)
        linea_vista = vista_nuevo; % puntos [x y] de la línea vista, en ejes del coche
    end
    P = pista;                   % devolver lo guardado
    local = usar_local;          % ¿controlLateral usa la línea de los conos? (lo lee sensores)
    vista = linea_vista;         % NUEVO: lo que ve el sensor, en ejes del coche (lo lee controlLongitudinal)
end
