% =========================================================
%  LQR Ball & Beam — Simulation et visualisation
%  Master Automatique — Projet de Fin d'Études 2024
% =========================================================
%
%  Ce script :
%    1) Charge le gain LQR calculé par lqr_design.m
%    2) Simule la réponse à un échelon de position
%    3) Trace r(t), θ(t), u(t) et le plan de phase
%    4) Calcule et affiche les indicateurs de performance

clear; clc; close all;

fprintf('==========================================================\n');
fprintf('  Simulation Ball & Beam — Rétroaction LQR\n');
fprintf('==========================================================\n\n');

% ----------------------------------------------------------
%  1. CHARGEMENT DES RÉSULTATS LQR
% ----------------------------------------------------------
if ~isfile('lqr_results.mat')
    fprintf('Fichier lqr_results.mat introuvable.\n');
    fprintf('Lancement automatique de lqr_design.m...\n\n');
    lqr_design;
end

load('lqr_results.mat');   % importe A, B, C, D, K, N_r, beta, etc.

fprintf('Gain LQR chargé : K = [%.4f  %.4f  %.4f  %.4f]\n\n', ...
        K(1), K(2), K(3), K(4));

% ----------------------------------------------------------
%  2. PARAMÈTRES DE SIMULATION
% ----------------------------------------------------------
r_ref    = 0.5;    % Consigne de position (échelon)              [m]
t_fin    = 15;     % Durée totale de la simulation               [s]
x0       = zeros(4,1);   % Conditions initiales (bille au repos) [—]

% Saturation de la commande (couple maximal admissible)
u_max    = 10;     % Couple maximal                              [N·m]

fprintf('── Paramètres de simulation ─────────────────────────────\n');
fprintf('  Consigne r*   = %.2f m\n', r_ref);
fprintf('  Durée         = %.1f s\n', t_fin);
fprintf('  Couple max    = ±%.1f N·m\n', u_max);
fprintf('  Cond. init.   x₀ = [0 0 0 0]ᵀ\n\n');

% ----------------------------------------------------------
%  3. SIMULATION PAR INTÉGRATION NUMÉRIQUE (ode45)
% ----------------------------------------------------------
%
%  Loi de commande avec précompensation :
%    u(t) = N_r·r* − K·x(t)   (saturée à ±u_max)

options = odeset('RelTol', 1e-6, 'AbsTol', 1e-9);

[t, X] = ode45(@(t, x) ball_beam_cl(t, x, A, B, K, N_r, r_ref, u_max), ...
               [0, t_fin], x0, options);

% Recalcul du signal de commande sur toute la trajectoire simulée
U = zeros(length(t), 1);
for k = 1:length(t)
    u_raw   = N_r * r_ref - K * X(k,:)';
    U(k)    = max(min(u_raw, u_max), -u_max);
end

fprintf('Simulation terminée : %d points calculés.\n\n', length(t));

% ----------------------------------------------------------
%  4. INDICATEURS DE PERFORMANCE
% ----------------------------------------------------------
r_vect   = X(:, 1);    % Position de la bille
theta_vect = X(:, 3);  % Angle de la barre

% Temps de montée : de 10 % à 90 % de r_ref
idx_10 = find(r_vect >= 0.10 * r_ref, 1, 'first');
idx_90 = find(r_vect >= 0.90 * r_ref, 1, 'first');
if ~isempty(idx_10) && ~isempty(idx_90)
    t_montee = t(idx_90) - t(idx_10);
else
    t_montee = NaN;
end

% Dépassement maximal
r_max  = max(r_vect);
depass = max(0, (r_max - r_ref) / r_ref * 100);   % en %

% Temps de stabilisation à ±5 % de r_ref
bande = 0.05 * r_ref;
idx_stab = find(abs(r_vect - r_ref) > bande, 1, 'last');
if isempty(idx_stab)
    t_stab = 0;
else
    t_stab = t(idx_stab);
end

% Erreur statique en fin de simulation
erreur_finale = abs(r_vect(end) - r_ref);

fprintf('── Indicateurs de performance ───────────────────────────\n');
fprintf('  Temps de montée  (10%%→90%%)  : %.3f s\n', t_montee);
fprintf('  Dépassement maximal          : %.2f %%\n', depass);
fprintf('  Temps de stabilisation (5%%) : %.3f s\n', t_stab);
fprintf('  Erreur statique finale       : %.4e m\n\n', erreur_finale);

% ----------------------------------------------------------
%  5. TRACÉ DES RÉSULTATS
% ----------------------------------------------------------

fig = figure('Name', 'LQR Ball & Beam — Résultats de simulation', ...
             'NumberTitle', 'off', 'Position', [100, 80, 1100, 750]);

% ── Sous-figure 1 : Position de la bille ──────────────────
ax1 = subplot(2, 3, [1, 2]);
plot(t, r_vect, 'b-', 'LineWidth', 2); hold on;
yline(r_ref,    'r--', 'LineWidth', 1.5, 'Label', 'r^* = consigne');
yline(r_ref * (1 + 0.05), 'k:', 'LineWidth', 1, 'Label', '+5%');
yline(r_ref * (1 - 0.05), 'k:', 'LineWidth', 1, 'Label', '-5%');
if ~isnan(t_stab) && t_stab > 0
    xline(t_stab, 'g--', 'LineWidth', 1.2, 'Label', sprintf('t_s=%.2fs', t_stab));
end
xlabel('Temps [s]'); ylabel('r(t)  [m]');
title('Position de la bille');
legend('r(t)', 'Consigne r^*', 'Location', 'southeast');
grid on; xlim([0, t_fin]); ylim([-0.1, r_ref * 1.4]);

% ── Sous-figure 2 : Angle de la barre ─────────────────────
ax2 = subplot(2, 3, 3);
plot(t, rad2deg(theta_vect), 'm-', 'LineWidth', 2);
xlabel('Temps [s]'); ylabel('\theta(t)  [°]');
title('Angle de la barre');
yline(0, 'k--', 'LineWidth', 1);
grid on; xlim([0, t_fin]);

% ── Sous-figure 3 : Commande (couple) ─────────────────────
ax3 = subplot(2, 3, [4, 5]);
plot(t, U, 'r-', 'LineWidth', 2); hold on;
yline( u_max, 'k--', 'LineWidth', 1, 'Label', sprintf('+%.0f N·m', u_max));
yline(-u_max, 'k--', 'LineWidth', 1, 'Label', sprintf('-%.0f N·m', u_max));
xlabel('Temps [s]'); ylabel('u(t) = \tau  [N·m]');
title('Signal de commande (couple)');
grid on; xlim([0, t_fin]);

% ── Sous-figure 4 : Plan de phase (r, ṙ) ─────────────────
ax4 = subplot(2, 3, 6);
r_dot_vect = X(:, 2);
plot(r_vect, r_dot_vect, 'Color', [0.2, 0.6, 0.2], 'LineWidth', 2); hold on;
plot(r_vect(1), r_dot_vect(1), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
plot(r_ref,     0,            'r*', 'MarkerSize', 10);
xlabel('r  [m]'); ylabel('\dot{r}  [m/s]');
title('Portrait de phase  (r, \dot{r})');
legend('Trajectoire', 'x_0', 'Équilibre', 'Location', 'northeast');
grid on;

sgtitle('Système Ball \& Beam — Régulateur LQR Optimal', 'FontSize', 14, 'FontWeight', 'bold');

% Sauvegarde de la figure
exportgraphics(fig, 'resultats_lqr.pdf', 'Resolution', 150);
fprintf('Figure sauvegardée : resultats_lqr.pdf\n');

% ----------------------------------------------------------
%  6. RÉPONSE FRÉQUENTIELLE EN BOUCLE FERMÉE
% ----------------------------------------------------------
A_BF  = A - B * K;
B_ref = B * N_r;          % entrée = r_ref
sys_BF = ss(A_BF, B_ref, C, D);

fig2 = figure('Name', 'Diagrammes fréquentiels', ...
              'NumberTitle', 'off', 'Position', [200, 100, 900, 450]);

subplot(1, 2, 1);
bode(sys_BF); grid on;
title('Bode — Boucle fermée  r^* → r');

subplot(1, 2, 2);
pzmap(sys_BF); grid on;
title('Plan des pôles/zéros — Boucle fermée');

exportgraphics(fig2, 'bode_pzmap.pdf', 'Resolution', 150);
fprintf('Diagrammes fréquentiels sauvegardés : bode_pzmap.pdf\n');

fprintf('\n==========================================================\n');
fprintf('  Simulation terminée avec succès.\n');
fprintf('==========================================================\n');


% ==========================================================
%  FONCTION LOCALE : dynamique en boucle fermée
% ==========================================================
function dx = ball_beam_cl(~, x, A, B, K, N_r, r_ref, u_max)
    % Loi de commande LQR avec précompensation et saturation
    u_raw = N_r * r_ref - K * x;
    u     = max(min(u_raw, u_max), -u_max);
    dx    = A * x + B * u;
end
