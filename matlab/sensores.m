% SENSORES - Recorrido autonomo y visualizacion de sensores mediante ROS 2.
clearvars; clc;
velocidad_kmh = 3.4;
validateattributes(velocidad_kmh, {'numeric'}, {'scalar','finite','positive'});

%% Conexion y escenario
docker = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'docker');
dominio = regexp(fileread(fullfile(docker,'.env')), ...
    '(?m)^\s*ROS_DOMAIN_ID\s*=\s*(\d+)\s*(?:#.*)?$', 'tokens','once');
assert(~isempty(dominio), 'Falta ROS_DOMAIN_ID en docker/.env.');
dominioROS2 = str2double(dominio{1});
assert(dominioROS2 <= 232, 'ROS_DOMAIN_ID debe estar entre 0 y 232.');

yaml = fileread(fullfile(docker,'config','scenario.yaml'));
seccion = @(nombre) regexp(yaml, ['(?ms)^' nombre ':\s*\n(.*?)(?=^\S|\z)'], 'tokens','once');
pista = seccion('track');
[longitud,altura,radio,ancho] = leer(pista,'length height corner_radius width',[40 26 8 1.5]);
[batalla,giro,vMax] = leer(seccion('robot'),'wheelbase max_steer_deg max_speed',[.3302 45 50/3.6]);
[trafico,vTrafico] = leer(seccion('traffic'),'count speed',[2 1]);
[lidarX,lidarY,alcance] = leer(seccion('lidar'),'x y max_range',[.27 0 30]);
periodo = 1/min(20,leer(seccion('simulation'),'rate_hz',20));
sentido = regexp(pista{1},'(?m)^\s+direction:\s*(ccw|cw)(?=\s|#|$)','tokens','once');
assert(~isempty(sentido), 'El sentido debe ser ccw o cw.');
assert(isfinite(periodo) && min([periodo batalla giro vMax alcance]) > 0, 'Limites del escenario invalidos.');
assert(ancho > 0 && radio > ancho/2 && 2*radio < min(longitud,altura), 'Geometria del circuito invalida.');
assert(ismember(trafico,0:6) && vTrafico > 0, 'Trafico invalido.');
velocidadAuto = min([velocidad_kmh/3.6, 50/3.6, vMax]);
if trafico > 0, velocidadAuto = min(velocidadAuto, .95*vTrafico); end
wMax = velocidadAuto*tand(min(30,giro))/batalla;

horario = strcmp(sentido{1},'cw');
centros = [1 -1; 1 1; -1 1; -1 -1].*([longitud altura]/2-radio);
a = reshape(linspace(-pi/2,0,101)' + (0:3)*pi/2,[],1);
ruta = repelem(centros,101,1) + (radio+(1-2*horario)*ancho/4)*[cos(a) sin(a)];
if horario, ruta = flipud(ruta); end
segmentos = circshift(ruta,-1,1)-ruta;
largos = vecnorm(segmentos,2,2);
acumulada = [0; cumsum(largos)];
longitudVuelta = acumulada(end);
unitarios = segmentos./largos;

%% Graficas
tag = 'SCI_explorar_sensores';
delete(findall(groot,'Type','figure','Tag',tag));
azul = [.05 .35 .65]; tinta = [.15 .15 .15];
figura = figure('Name','SCI | Exploracion de sensores','NumberTitle','off','Tag',tag, ...
    'Position',[100 100 1180 760],'MenuBar','none','ToolBar','none','Color',[.97 .97 .97], ...
    'DefaultAxesColor','w','DefaultAxesXColor',tinta,'DefaultAxesYColor',tinta,'DefaultTextColor',tinta, ...
    'DefaultAxesXGrid','on','DefaultAxesYGrid','on','DefaultAxesNextPlot','add');
estado = uicontrol(figura,'Style','text','Units','normalized','Position',[0 .945 1 .045], ...
    'FontSize',12,'FontWeight','bold','BackgroundColor',figura.Color,'ForegroundColor',tinta, ...
    'String',sprintf('Conectando sensores | ROS 2: dominio %d',dominioROS2));
% Ejes fijos para que el cambio de limites no recalcule toda la distribucion.
vista = max(1,min(2,ancho));
ejeLidar = axes(figura,'Position',[.06 .56 .42 .335],'DataAspectRatio',[1 1 1], ...
    'XLim',vista*[-1 3],'YLim',vista*[-1 1]);
rayos = line(ejeLidar,nan,nan,'Color',[.65 .8 .9]);
puntos = line(ejeLidar,nan,nan,'LineStyle','none','Marker','.','Color',azul,'MarkerSize',10);
line(ejeLidar,[-.13 .45 .45 -.13 -.13],[-.171 -.171 .171 .171 -.171],'Color',tinta,'LineWidth',2);
line(ejeLidar,[0 .7 .55 nan .7 .55],[0 0 .06 nan 0 -.06],'Color',tinta,'LineWidth',1.5);
title(ejeLidar,'LiDAR'); xlabel(ejeLidar,'x (m)'); ylabel(ejeLidar,'y (m)');

ejeSonar = axes(figura,'Position',[.56 .56 .42 .335],'XLim',[-.7 7.7],'YLim',[0 1], ...
    'XTick',0:7,'XTickLabel',compose('sonar_%d',0:7),'TickLabelInterpreter','none');
% Las ocho barras comparten un unico objeto grafico.
barras = patch(ejeSonar,(0:7)+[-.4;.4;.4;-.4],zeros(4,8),azul);
etiquetas = text(ejeSonar,0:7,zeros(1,8),repmat({''},1,8),'HorizontalAlignment','center', ...
    'VerticalAlignment','bottom','FontSize',10,'FontWeight','bold','Color',tinta);
title(ejeSonar,'Sonares'); xlabel(ejeSonar,'Entrada del borroso'); ylabel(ejeSonar,'Distancia (m)');
[ejeV,lineaV,lineaVReal] = grafica(figura,.06,'Velocidad','V (km/h)',[0 1],azul);
[ejeW,lineaW,lineaWReal] = grafica(figura,.56,'Direccion equivalente (izquierda: +)','W (grados)',[-3 3],azul);

drawnow;
if ~isgraphics(figura), return; end

%% ROS 2
sellos = nan(10,2); llegadas = -inf(10,1);
mensajes = cell(1,10);
colision = false; vueltaCompletada = false;
avance = 0; sAnterior = nan; ultimoDibujo = -inf; ultimoEscalado = -inf;
n = ceil(30/periodo)+1;
muestras = nan(n,5); fila = 0;
limites = [1 1 3]; ejes = [ejeSonar ejeV ejeW];
geometria = []; textoAnterior = '';
lineas = [lineaV lineaVReal lineaW lineaWReal];
iniciado = false;
try
    nodo = ros2node('/matlab_explorar_sensores',dominioROS2);
    publicador = ros2publisher(nodo,'/r0/cmd_vel','geometry_msgs/Twist');
    cero = ros2message(publicador);
    orden = cero;
    suscribir = @(tema,tipo) ros2subscriber(nodo,['/r0/' tema],tipo,'Reliability','besteffort','Depth',1);
    sensoresROS = cell(1,10);
    sensoresROS{1} = suscribir('scan','sensor_msgs/LaserScan');
    sensoresROS{2} = suscribir('odom','nav_msgs/Odometry');
    for i = 1:8
        sensoresROS{i+2} = suscribir(sprintf('sonar%d',i-1),'sensor_msgs/Range');
    end
    choqueSub = suscribir('collision','std_msgs/Bool');
    clear suscribir;
    drawnow;
    fprintf('Exploracion ROS 2 en el dominio %d. Cierre la figura para terminar.\n',dominioROS2);

    % Control a 20 Hz como maximo y graficas a 10 Hz.
    reloj = tic;
    while isgraphics(figura)
        ahora = toc(reloj);
        sonares = nan(1,8);
        for i = 1:10
            msg = sensoresROS{i}.LatestMessage;
            mensajes{i} = msg;
            if isempty(msg), continue; end
            t = msg.header.stamp;
            if t.sec ~= sellos(i,1) || t.nanosec ~= sellos(i,2)
                sellos(i,:) = [double(t.sec) double(t.nanosec)];
                llegadas(i) = ahora;
            end
            if i > 2, sonares(i-2) = double(msg.range); end
        end
        choque = choqueSub.LatestMessage;
        colision = ~isempty(choque) && choque.data;
        scan = mensajes{1}; odom = mensajes{2};
        sonares = acotar(sonares,alcance);
        valido = all(ahora-llegadas <= .5) && ~isempty(choque) && ~isempty(scan) && ...
            ~isempty(odom) && all(isfinite(sonares));
        vReal = nan; direccionReal = nan;
        if ~isempty(odom)
            p = odom.pose.pose.position; q = odom.pose.pose.orientation;
            pos = [p.x p.y];
            rumbo = atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y^2+q.z^2));
            vReal = odom.twist.twist.linear.x;
            wReal = odom.twist.twist.angular.z;
            valido = valido && all(isfinite([pos rumbo vReal wReal]));
            if abs(vReal) >= .05 && isfinite(vReal) && isfinite(wReal)
                direccionReal = atand(batalla*wReal/vReal);
            end
        end
        if ~isempty(scan)
            distancias = acotar(double(scan.ranges(:)),alcance);
            datos = [numel(distancias) double(scan.angle_min) double(scan.angle_increment)];
            if ~isequal(datos,geometria)
                geometria = datos;
                angulos = datos(2)+(0:datos(1)-1)'*datos(3);
                frente = abs(angulos) < deg2rad(12);
                vectores = [cos(angulos) sin(angulos)];
                trazos = repmat([lidarX lidarY; nan(2,2)],datos(1),1);
            end
            valido = valido && datos(1)==90 && all(isfinite(datos)) && all(isfinite(distancias));
        end
        v = 0; w = 0; direccion = 0; obstaculo = false;
        if valido && ~colision
            iniciado = true;
            % Proyeccion sobre la ruta y objetivo a 80 cm por delante.
            d = pos-ruta;
            proy = max(0,min(largos,sum(d.*unitarios,2)));
            [~,k] = min(sum((d-proy.*unitarios).^2,2));
            s = acumulada(k)+proy(k);
            salto = mod(s-sAnterior+longitudVuelta/2,longitudVuelta)-longitudVuelta/2;
            if abs(salto) < 2, avance = avance+salto; end
            sAnterior = s;
            vueltaCompletada = avance >= longitudVuelta-.1;
            obstaculo = ~any(frente) || any(distancias(frente) < .85);
            if ~obstaculo && ~vueltaCompletada
                objetivo = mod(s+.8,longitudVuelta);
                k = find(acumulada <= objetivo,1,'last');
                delta = ruta(k,:) + (objetivo-acumulada(k))*unitarios(k,:) - pos;
                lateral = delta(2)*cos(rumbo)-delta(1)*sin(rumbo);
                v = velocidadAuto;
                w = max(-wMax,min(wMax,2*v*lateral/max(sum(delta.^2),.01)));
                direccion = atand(batalla*w/v);
            end
        end
        if iniciado
            orden.linear.x = v; orden.angular.z = w;
            send(publicador,orden);
        end
        fila = mod(fila,n)+1;
        muestras(fila,:) = [ahora 3.6*v 3.6*vReal direccion direccionReal];
        if ahora-ultimoDibujo >= .1 || colision || vueltaCompletada
            % Ordenar el buffer circular solo cuando se va a dibujar.
            idx = [fila+1:n 1:fila];
            historial = muestras(idx(muestras(idx,1) >= ahora-30),:);
            if ~isempty(scan)
                xy = [lidarX lidarY] + distancias.*vectores;
                trazos(2:3:end,:) = xy;
                set(rayos,'XData',trazos(:,1),'YData',trazos(:,2));
                set(puntos,'XData',xy(:,1),'YData',xy(:,2));
            end
            set(lineas,'XData',historial(:,1), ...
                {'YData'},num2cell(historial(:,2:5),1)');
            set(ejes(2:3),'XLim',[max(0,ahora-30) max(5,ahora)]);
            picoV = max(historial(:,2:3),[],'all','omitnan');
            picoW = max(abs(historial(:,4:5)),[],'all','omitnan');
            nuevos = [ceil(2.3*max(sonares))/2 ceil(2.4*picoV)/2 ceil(1.2*picoW)];
            nuevos = max([1 1 3],nuevos);
            reducir = ahora-ultimoEscalado >= 1;
            if reducir, ultimoEscalado = ahora; end
            cambios = nuevos > limites | (reducir & nuevos < .85*limites);
            for k = find(cambios)
                limites(k) = nuevos(k);
                ejes(k).YLim = [-limites(k)*(k==3) limites(k)];
            end
            barras.YData = [zeros(2,8); sonares; sonares];
            for k = 1:8
                if isfinite(sonares(k))
                    set(etiquetas(k),'String',sprintf('%.2f',sonares(k)), ...
                        'Position',[k-1 sonares(k)+.02*limites(1) 0]);
                else
                    etiquetas(k).String = '';
                end
            end
            color = tinta;
            if colision
                texto = 'Colision: movimiento bloqueado. Reinicie la simulacion.';
                color = [.75 .05 .05];
            elseif ~valido
                texto = 'Esperando medidas validas y recientes. Vehiculo detenido.';
                color = [.45 .45 .45];
            elseif vueltaCompletada
                texto = 'Vuelta completada. Vehiculo detenido.';
            elseif obstaculo
                texto = 'Autonomo: detenido ante un obstaculo. No realiza adelantamientos.';
            else
                texto = sprintf('Autonomo | vuelta = %.0f %% | Consigna: V = %.1f km/h | W = %.1f grados', ...
                    100*avance/longitudVuelta,3.6*v,direccion);
            end
            if ~strcmp(texto,textoAnterior)
                set(estado,'String',texto,'ForegroundColor',color);
                textoAnterior = texto;
            end
            ultimoDibujo = ahora;
            drawnow limitrate;
        end
        if colision || vueltaCompletada, break; end
        pause(max(.001,periodo-(toc(reloj)-ahora)));
    end
catch err
    if iniciado
        try
            send(publicador,cero);
        catch
            % El simulador tambien frena tras 1 s sin ordenes.
        end
    end
    clear suscribir sensoresROS choqueSub publicador nodo;
    if isgraphics(figura)
        set(estado,'String','Exploracion detenida por un error. Consulte la ventana de comandos.', ...
            'ForegroundColor',[.75 .05 .05]);
    end
    rethrow(err);
end
if iniciado, send(publicador,cero); pause(.05); end
clear sensoresROS choqueSub publicador nodo;
fprintf('Exploracion finalizada.\n');

function varargout = leer(bloque,campos,valores)
    assert(~isempty(bloque),'Falta una seccion del escenario para %s.',campos);
    claves = strsplit(campos);
    for j = 1:numel(claves)
        dato = regexp(bloque{1},['(?m)^\s+' claves{j} ':\s*([-+\d.eE]+)'],'tokens','once');
        if ~isempty(dato), valores(j) = str2double(dato{1}); end
    end
    assert(all(isfinite(valores)),'Parametros invalidos en %s.',campos);
    varargout = num2cell(valores);
end

function d = acotar(d,alcance)
    % +Inf significa que no hay retorno. Una medida negativa o NaN es invalida.
    d(d > alcance) = alcance;
    d(d < 0) = nan;
end

function [ax,consigna,real] = grafica(figura,x,nombre,unidad,limites,azul)
    ax = axes(figura,'Position',[x .09 .42 .335],'YLim',limites,'XLim',[0 5]);
    consigna = line(ax,nan,nan,'Color',azul,'LineWidth',1.5);
    real = line(ax,nan,nan,'Color',[.85 .35 .08],'LineWidth',1.2);
    title(ax,nombre); xlabel(ax,'Tiempo (s)'); ylabel(ax,unidad);
    text(ax,.02,.94,'Consigna','Units','normalized','Color',azul,'FontWeight','bold','BackgroundColor','w');
    text(ax,.02,.85,'Real','Units','normalized','Color',real.Color,'FontWeight','bold','BackgroundColor','w');
end
