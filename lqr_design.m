% =========================================================
%  LQR Ball & Beam — Modélisation et synthèse du régulateur
%  Master Automatique — Projet de Fin d'Études 2024
% =========================================================
%
%  Ce script :
%    1) Définit les paramètres physiques du système Ball & Beam
%    2) Construit le modèle linéarisé en espace d'état
%    3) Vérifie commandabilité et observabilité
%    4) Calcule le gain LQR optimal via l'équation de Riccati
%    5) Sauvegarde les résultats dans lqr_results.mat

clear; clc; close all;

fprintf('==========================================================\n');
fprintf('  Régulateur LQR — Système Ball & Beam\n');
fprintf('  Master Automatique 2024\n');
fprintf('==========================================================\n\n');

% ----------------------------------------------------------
%  1. PARAMÈTRES PHYSIQUES
% ----------------------------------------------------------
m_bille  = 0.11;          % Masse de la bille                 [kg]
R_bille  = 0.015;         % Rayon de la bille                 [m]
g        = 9.81;           % Accélération gravitationnelle     [m/s²]
L_barre  = 1.0;            % Longueur de la barre              [m]
J_barre  = 0.10;           % Moment d'inertie de la barre      [kg·m²]
%   J_barre peut être affiné selon la géométrie réelle :
%   barre uniforme : J = (1/12)*M_barre*L_barre^2

J_bille  = (2/5) * m_bille * R_bille^2;   % Sphère pleine     [kg·m²]

fprintf('── Paramètres physiques ─────────────────────────────────\n');
fprintf('  Masse de la bille    m  = %.4f kg\n',  m_bille);
fprintf('  Rayon de la bille    R  = %.4f m\n',   R_bille);
fprintf('  Longueur barre       L  = %.2f m\n',   L_barre);
fprintf('  Inertie barre        Jb = %.4f kg·m²\n', J_barre);
fprintf('  Inertie bille        Jv = %.2e kg·m²\n\n', J_bille);

% ----------------------------------------------------------
%  2. MODÈLE EN ESPACE D'ÉTAT LINÉARISÉ
% ----------------------------------------------------------
%
%  Vecteur d'état : x = [r ; ṙ ; θ ; θ̇]
%    r   : position de la bille sur la barre        [m]
%    ṙ   : vitesse de la bille                      [m/s]
%    θ   : angle d'inclinaison de la barre          [rad]
%    θ̇   : vitesse angulaire de la barre            [rad/s]
%
%  Entrée     : u = τ  (couple sur la barre)        [N·m]
%  Sortie     : y = r  (position de la bille)       [m]
%
%  Équations linéarisées (autour de r₀=0, θ₀=0) :
%    r̈ = β·θ       avec β = −5g/7  ≈ −7.007 m·s⁻²·rad⁻¹
%    θ̈ = τ / J_barre
%
%  Le terme centripète m·r·θ̇² est d'ordre 2 → négligé.

beta = -(5 * g) / 7;      % Couplage cinématique bille-barre  [m·s⁻²·rad⁻¹]

fprintf('── Modèle linéarisé ─────────────────────────────────────\n');
fprintf('  Coefficient β = -5g/7 = %.4f m·s⁻²·rad⁻¹\n\n', beta);

% Matrice dynamique
A = [ 0,  1,    0,  0 ;
      0,  0, beta,  0 ;
      0,  0,    0,  1 ;
      0,  0,    0,  0 ];

% Matrice d'entrée
B = [ 0 ;
      0 ;
      0 ;
      1 / J_barre ];

% Matrice de sortie (position de la bille)
C = [1, 0, 0, 0];

% Matrice de transmission directe
D = 0;

n = size(A, 1);   % Ordre du système

fprintf('Matrice A :\n'); disp(A);
fprintf('Matrice B :\n'); disp(B);
fprintf('Matrice C : '); disp(C);

% ----------------------------------------------------------
%  3. ANALYSE STRUCTURELLE
% ----------------------------------------------------------

% ── Commandabilité ──
M_cmd = ctrb(A, B);
rang_cmd = rank(M_cmd);

fprintf('── Analyse structurelle ─────────────────────────────────\n');
fprintf('Rang matrice de commandabilité : %d / %d  →  ', rang_cmd, n);
if rang_cmd == n
    fprintf('COMMANDABLE ✓\n');
else
    error('Système non commandable. Vérifier les paramètres.');
end

% ── Observabilité ──
M_obs = obsv(A, C);
rang_obs = rank(M_obs);

fprintf('Rang matrice d''observabilité   : %d / %d  →  ', rang_obs, n);
if rang_obs == n
    fprintf('OBSERVABLE ✓\n\n');
else
    fprintf('NON observable avec C = [1 0 0 0]\n');
    fprintf('  → Il faut mesurer (ou estimer) θ et θ̇ pour l''observateur.\n\n');
end

% Pôles en boucle ouverte
poles_BO = eig(A);
fprintf('Pôles en boucle ouverte : ');
fprintf('%.4f  ', poles_BO); fprintf('\n');
fprintf('  → Quadruple intégrateur : système marginalement stable.\n\n');

% ----------------------------------------------------------
%  4. SYNTHÈSE LQR
% ----------------------------------------------------------
%
%  Critère quadratique :  J = ∫₀^∞ (x'Qx + u'Ru) dt
%
%  Choix de Q selon la règle de Bryson :
%    Q_ii = 1 / x_i_max²   (valeur maximale admissible de chaque état)
%
%  Valeurs maximales supposées :
%    r_max   = 0.5  m      → Q(1,1) = 4   ; ici majoré à 100 (critère sévère)
%    ṙ_max   = 0.5  m/s    → Q(2,2) = 4
%    θ_max   = 0.5  rad    → Q(3,3) = 4   ; ici 10
%    θ̇_max   = 1.0  rad/s  → Q(4,4) = 1
%
%  u_max = 5 N·m → R = 1/u_max² = 0.04 ; ici R = 0.001 (réponse rapide)
%
%  On peut ajuster Q et R pour modifier le compromis rapidité/effort.

Q = diag([100, 1, 10, 1]);
%   Q(1,1) = 100 → forte pénalité sur l'erreur de position r
%   Q(2,2) = 1   → pénalité modérée sur la vitesse ṙ
%   Q(3,3) = 10  → pénalité modérée sur l'angle θ
%   Q(4,4) = 1   → pénalité modérée sur θ̇

R_cout = 0.001;
%   Faible pénalité sur le couple → acceptation d'un effort important
%   Augmenter R_cout pour réduire l'effort au détriment de la rapidité

fprintf('── Pondérations LQR ─────────────────────────────────────\n');
fprintf('Q = diag('); fprintf('%.0f  ', diag(Q)); fprintf(')\n');
fprintf('R = %.4f\n\n', R_cout);

% Résolution de l'équation algébrique de Riccati et calcul du gain K
[K, P, poles_BF] = lqr(A, B, Q, R_cout);

fprintf('── Résultats LQR ────────────────────────────────────────\n');
fprintf('Gain optimal K :\n');
fprintf('  K = [%.4f  %.4f  %.4f  %.4f]\n\n', K(1), K(2), K(3), K(4));

fprintf('Matrice de Riccati P :\n'); disp(P);

fprintf('Pôles placés en boucle fermée :\n');
for i = 1:n
    if imag(poles_BF(i)) >= 0
        fprintf('  λ%d = %.4f + %.4fj\n', i, real(poles_BF(i)), imag(poles_BF(i)));
    else
        fprintf('  λ%d = %.4f − %.4fj\n', i, real(poles_BF(i)), abs(imag(poles_BF(i))));
    end
end
fprintf('\n');

% ----------------------------------------------------------
%  5. VÉRIFICATION DE LA STABILITÉ EN BOUCLE FERMÉE
% ----------------------------------------------------------

A_BF = A - B * K;
vp_BF = eig(A_BF);

fprintf('── Vérification stabilité BF ────────────────────────────\n');
if all(real(vp_BF) < 0)
    fprintf('Toutes les valeurs propres ont une partie réelle négative.\n');
    fprintf('→ Système en BOUCLE FERMÉE ASYMPTOTIQUEMENT STABLE ✓\n\n');
else
    warning('Des valeurs propres instables détectées !');
end

% Marge de gain approximative (analyse fréquentielle)
sys_BO = ss(A, B, K, 0);   % Boucle ouverte au sens entrée-sortie gain
[Gm, Pm, ~, ~] = margin(sys_BO(1));
fprintf('Marge de gain (approx.)   : %.2f dB\n', 20*log10(Gm));
fprintf('Marge de phase (approx.)  : %.2f °\n\n', Pm);

% ----------------------------------------------------------
%  6. GAIN DE PRÉCOMPENSATION
% ----------------------------------------------------------
%
%  Pour suivre un échelon r* sans erreur statique :
%    u = N_r * r* − K * x
%
%  En régime permanent (ẋ=0) : x_ss = [r* ; 0 ; 0 ; 0]', u_ss = 0.
%  On montre que N_r = K(1) (premier élément du vecteur K).

N_r = K(1);
fprintf('── Précompensation ──────────────────────────────────────\n');
fprintf('Gain de précompensation N_r = K(1) = %.4f\n', N_r);
fprintf('Loi de commande : u(t) = %.4f·r*(t) − K·x(t)\n\n', N_r);

% ----------------------------------------------------------
%  7. SAUVEGARDE
% ----------------------------------------------------------
R_lqr = R_cout;   % renommage pour éviter conflit de noms à la sauvegarde
save('lqr_results.mat', ...
     'A', 'B', 'C', 'D', ...
     'K', 'P', 'poles_BF', ...
     'Q', 'R_lqr', 'N_r', ...
     'm_bille', 'R_bille', 'g', 'L_barre', 'J_barre', 'J_bille', ...
     'beta', 'n');

fprintf('Résultats sauvegardés dans : lqr_results.mat\n');
fprintf('==========================================================\n');
