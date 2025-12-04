% PID Tuning Dashboard - Ball Balancing Robot
% Visualizza componenti P, I, D e Tracking in tempo reale
clear; clc; close all;

% --- CONFIGURAZIONE ---
serialPort = "COM5";  % <--- CAMBIARE CON LA TUA PORTA
baudRate = 9600;
windowWidth = 300;    % Numero campioni visibili (aumenta per vedere più storia)
% ----------------------

% Reset connessione seriale
if ~isempty(instrfind)
    fclose(instrfind);
    delete(instrfind);
end
device = serialport(serialPort, baudRate);
configureTerminator(device, "CR/LF");
flush(device);

% --- SETUP GRAFICO ---
fig = figure('Name', 'PID Tuning Dashboard', 'Position', [50, 50, 1200, 800]);

% -- ASSE X (Colonna Sinistra) --

% 1) Tracking X (Alto-Sinistra)
ax1 = subplot(2, 2, 1);
hRefX = animatedline(ax1, 'Color', '#77AC30', 'LineWidth', 2, 'DisplayName', 'Setpoint'); % Verde
hPosX = animatedline(ax1, 'Color', '#0072BD', 'LineWidth', 1.5, 'DisplayName', 'Posizione'); % Blu
title(ax1, 'ASSE X: Tracking Posizione');
ylabel(ax1, 'mm');
legend(ax1, 'show', 'Location', 'northwest');
grid(ax1, 'on');

% 2) Componenti PID X (Basso-Sinistra)
ax3 = subplot(2, 2, 3);
hPx = animatedline(ax3, 'Color', '#D95319', 'LineWidth', 1, 'DisplayName', 'Prop (P)'); % Arancio
hIx = animatedline(ax3, 'Color', '#EDB120', 'LineWidth', 1, 'DisplayName', 'Int (I)');  % Giallo
hDx = animatedline(ax3, 'Color', '#7E2F8E', 'LineWidth', 1, 'DisplayName', 'Deriv (D)');% Viola
hOutX = animatedline(ax3, 'Color', 'k', 'LineWidth', 1.5, 'DisplayName', 'Servo (Angolo)'); % Nero
title(ax3, 'ASSE X: Componenti PID & Output');
ylabel(ax3, 'Valore / Gradi');
legend(ax3, 'show', 'Location', 'best');
grid(ax3, 'on');


% -- ASSE Y (Colonna Destra) --

% 3) Tracking Y (Alto-Destra)
ax2 = subplot(2, 2, 2);
hRefY = animatedline(ax2, 'Color', '#77AC30', 'LineWidth', 2, 'DisplayName', 'Setpoint');
hPosY = animatedline(ax2, 'Color', '#0072BD', 'LineWidth', 1.5, 'DisplayName', 'Posizione');
title(ax2, 'ASSE Y: Tracking Posizione');
ylabel(ax2, 'mm');
legend(ax2, 'show', 'Location', 'northwest');
grid(ax2, 'on');

% 4) Componenti PID Y (Basso-Destra)
ax4 = subplot(2, 2, 4);
hPy = animatedline(ax4, 'Color', '#D95319', 'LineWidth', 1, 'DisplayName', 'Prop (P)');
hIy = animatedline(ax4, 'Color', '#EDB120', 'LineWidth', 1, 'DisplayName', 'Int (I)');
hDy = animatedline(ax4, 'Color', '#7E2F8E', 'LineWidth', 1, 'DisplayName', 'Deriv (D)');
hOutY = animatedline(ax4, 'Color', 'k', 'LineWidth', 1.5, 'DisplayName', 'Servo (Angolo)');
title(ax4, 'ASSE Y: Componenti PID & Output');
ylabel(ax4, 'Valore / Gradi');
legend(ax4, 'show', 'Location', 'best');
grid(ax4, 'on');


% --- LOOP ACQUISIZIONE ---
disp('Dashboard attiva. Ctrl+C per terminare.');
t = 0;

while true
    try
        lineStr = readline(device);
        data = str2double(split(lineStr, ','));
        
        if length(data) == 12
            % Parsing dati Asse X
            refX = data(1); posX = data(2);
            valPx = data(3); valIx = data(4); valDx = data(5); outX = data(6);
            
            % Parsing dati Asse Y
            refY = data(7); posY = data(8);
            valPy = data(9); valIy = data(10); valDy = data(11); outY = data(12);
            
            % Aggiornamento Grafici X
            addpoints(hRefX, t, refX); addpoints(hPosX, t, posX);
            addpoints(hPx, t, valPx); addpoints(hIx, t, valIx);
            addpoints(hDx, t, valDx); addpoints(hOutX, t, outX);
            
            % Aggiornamento Grafici Y
            addpoints(hRefY, t, refY); addpoints(hPosY, t, posY);
            addpoints(hPy, t, valPy); addpoints(hIy, t, valIy);
            addpoints(hDy, t, valDy); addpoints(hOutY, t, outY);
            
            % Scorrimento Assi
            allAxes = [ax1, ax2, ax3, ax4];
            for i=1:4
                xlim(allAxes(i), [t-windowWidth, t+10]);
            end
            
            drawnow limitrate;
            t = t + 1;
        end
    catch
        % Gestione errori seriali minimi
    end
end
