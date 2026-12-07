% Guarda una figura como PNG
function guardar(f, archivo)
    drawnow;
    try
        exportgraphics(f, archivo, 'Resolution', 150);
    catch
        print(f, archivo, '-dpng', '-r150');
    end
end
