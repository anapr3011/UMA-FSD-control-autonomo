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
%
% Usa una variable persistent: MATLAB la conserva entre llamadas a esta función
% mientras no se haga "clear all" o "clear pistaCompartida".
% controlLongitudinal compara la pista con la que usó para su perfil y lo
% recalcula si cambia, así que pasar de una prueba a otra no da problemas.
function [P, local] = pistaCompartida(path_nuevo, local_nuevo) % path_nuevo y local_nuevo son opcionales: con ellos guarda, sin ellos solo lee
    persistent pista usar_local % variables que MATLAB conserva entre llamadas a esta función
    if isempty(usar_local), usar_local = false; end % al principio: sin línea de conos
    if nargin >= 1 % nargin = cuántos argumentos se han pasado: si llega la pista, se guarda
        pista = path_nuevo;      % guardar (copiar una matriz en MATLAB no la duplica si no cambia)
    end
    if nargin >= 2 % NUEVO: si llega también local, se guarda (lo hace controlLateral)
        usar_local = local_nuevo;
    end
    P = pista;                   % devolver lo guardado
    local = usar_local;          % ¿controlLateral usa la línea de los conos? (lo lee sensores)
end
