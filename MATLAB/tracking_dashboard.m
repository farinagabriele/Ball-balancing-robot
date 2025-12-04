% Configurazione Iniziale
clear; clc; close all;

% --- IMPOSTAZIONI ---
serialPort = "COM5";  % Porta a cui è collegato Arduino
baudRate = 9600;      % Stesso valore del Serial.begin di Arduino
windowWidth = 200;    % Numero di campioni da mostrare nella finestra mobile
% --------------------

% Gestione connessione seriale
if ~isempty(instrfind)
    fclose(instrfind);
    delete(instrfind);
end
device = serialport(serialPort, baudRate);
configureTerminator(device, "CR/LF");
flush(device);

% --- PREPARAZIONE GRAFICI (Griglia 2x2) ---
fig = figure('Name', 'Ball Balancing - System Monitor', 'Position', [100, 100, 1000, 800]);

% 1) ASSE X: Posizione vs Riferimento (Top-Left)
ax1 = subplot(2, 2, 1);
hRefX = animatedline(ax1, 'Color', '#77AC30', 'LineWidth', 2, 'DisplayName', 'Setpoint X'); % Verde
hPosX = animatedline(ax1, 'Color', '#0072BD', 'LineWidth', 1.5, 'DisplayName', 'Posizione X'); % Blu
title(ax1, 'ASSE X: Tracking');
ylabel(ax1, 'Posizione (mm)');
legend(ax1, 'show', 'Location', 'northwest');
grid(ax1, 'on');

% 2) ASSE Y: Posizione vs Riferimento (Top-Right)
ax2 = subplot(2, 2, 2);
hRefY = animatedline(ax2, 'Color', '#77AC30', 'LineWidth', 2, 'DisplayName', 'Setpoint Y');
hPosY = animatedline(ax2, 'Color', '#0072BD', 'LineWidth', 1.5, 'DisplayName', 'Posizione Y');
title(ax2, 'ASSE Y: Tracking');
ylabel(ax2, 'Posizione (mm)');
legend(ax2, 'show', 'Location', 'northwest');
grid(ax2, 'on');

% 3) ASSE X: Controllo vs Attuazione (Bottom-Left)
ax3 = subplot(2, 2, 3);
hPidX = animatedline(ax3, 'Color', '#D95319', 'LineWidth', 1, 'DisplayName', 'PID Calcolato'); % Arancione
hSrvX = animatedline(ax3, 'Color', 'k', 'LineWidth', 1.5, 'DisplayName', 'Servo Output');      % Nero
title(ax3, 'ASSE X: Controllo');
ylabel(ax3, 'Azione (Gradi / Arb.)');
legend(ax3, 'show', 'Location', 'northwest');
grid(ax3, 'on');

% 4) ASSE Y: Controllo vs Attuazione (Bottom-Right)
ax4 = subplot(2, 2, 4);
hPidY = animatedline(ax4, 'Color', '#D95319', 'LineWidth', 1, 'DisplayName', 'PID Calcolato');
hSrvY = animatedline(ax4, 'Color', 'k', 'LineWidth', 1.5, 'DisplayName', 'Servo Output');
title(ax4, 'ASSE Y: Controllo');
ylabel(ax4, 'Azione (Gradi / Arb.)');
legend(ax4, 'show', 'Location', 'northwest');
grid(ax4, 'on');

% --- LOOP DI ACQUISIZIONE ---
disp('Acquisizione avviata. Premi Ctrl+C nella Command Window per fermare.');

t = 0;
while true
    try
        % Leggi la riga seriale
        dataLine = readline(device);
        
        % Parsing dei dati (si aspettano 8 valori)
        data = str2double(split(dataLine, ','));
        
        if length(data) == 8
            % Estrazione variabili per chiarezza
            spX = data(1); posX = data(2); pidX = data(3); srvX = data(4);
            spY = data(5); posY = data(6); pidY = data(7); srvY = data(8);
            
            % Aggiornamento Grafici ASSE X
            addpoints(hRefX, t, spX);
            addpoints(hPosX, t, posX);
            
            addpoints(hPidX, t, pidX);
            addpoints(hSrvX, t, srvX);
            
            % Aggiornamento Grafici ASSE Y
            addpoints(hRefY, t, spY);
            addpoints(hPosY, t, posY);
            
            addpoints(hPidY, t, pidY);
            addpoints(hSrvY, t, srvY);
            
            % Gestione finestra mobile (scorrimento)
            axList = [ax1, ax2, ax3, ax4];
            for i = 1:4
                xlim(axList(i), [t-windowWidth, t+10]);
            end
            
            drawnow limitrate;
            t = t + 1;
        end
    catch ME
        % Ignora errori di parsing momentanei (es. riga incompleta)
    end
end
