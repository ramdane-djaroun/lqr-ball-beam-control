# Régulateur LQR — Système Ball & Beam

Projet de Fin d'Études · Master Automatique 2024

---

## Description du système

Le système **Ball & Beam** (bille sur barre) est un banc d'essai classique en automatique non linéaire. Une bille de masse $m$ roule librement sur une barre de longueur $L$ dont l'inclinaison $\theta$ est commandée par un actionneur rotatif (servo-moteur ou moteur à courant continu). L'objectif est de maintenir la bille en une position de référence $r^*$ malgré les perturbations.

```
         τ (couple)
         ↓
    ┌────────────────────────────────────────┐
    │          ● bille (masse m)             │  ← barre inclinable (angle θ)
    └────────────────────────────────────────┘
         ←── r(t) : position de la bille ───→
```

**Caractéristiques dynamiques notables :**
- Système intrinsèquement **instable en boucle ouverte**
- Non linéaire (produit $r \dot{\theta}^2$, terme en $\sin\theta$)
- Après linéarisation : intégrateur double sur la position → régulation impossible par PID simple sans compensation

---

## Modèle physique

### Variables et paramètres

| Symbole | Description | Valeur typique |
|---------|-------------|---------------|
| $r$ | Position de la bille sur la barre | — |
| $\theta$ | Angle d'inclinaison de la barre | — |
| $m$ | Masse de la bille | 0,11 kg |
| $R$ | Rayon de la bille | 0,015 m |
| $g$ | Accélération gravitationnelle | 9,81 m/s² |
| $L$ | Longueur de la barre | 1,0 m |
| $J_b$ | Moment d'inertie de la bille | $\tfrac{2}{5}mR^2$ |
| $J_{\text{barre}}$ | Moment d'inertie de la barre | 0,1 kg·m² |
| $\tau$ | Couple appliqué à la barre (entrée) | — |

### Équations de Lagrange (modèle non linéaire)

$$\left(m + \frac{J_b}{R^2}\right)\ddot{r} \;-\; m\,r\,\dot{\theta}^2 \;+\; m\,g\,\sin\theta = 0$$

$$\left(J_{\text{barre}} + m\,r^2\right)\ddot{\theta} \;+\; 2\,m\,r\,\dot{r}\,\dot{\theta} \;+\; m\,g\,r\,\cos\theta = \tau$$

### Linéarisation autour de l'équilibre $(r_0=0,\;\theta_0=0)$

En négligeant les termes d'ordre supérieur ($r\dot{\theta}^2 \approx 0$, $\sin\theta \approx \theta$, $\cos\theta \approx 1$) :

$$\ddot{r} = -\frac{5g}{7}\,\theta \;=:\; \beta\,\theta \qquad \left(\beta = -\frac{5g}{7} \approx -7{,}007 \;\text{m·s}^{-2}\text{·rad}^{-1}\right)$$

$$\ddot{\theta} = \frac{\tau}{J_{\text{barre}}}$$

---

## Représentation en espace d'état

### Vecteur d'état

$$\mathbf{x} = \begin{bmatrix} r \\ \dot{r} \\ \theta \\ \dot{\theta} \end{bmatrix}, \qquad u = \tau, \qquad y = r$$

### Matrices du modèle linéaire

$$\dot{\mathbf{x}} = A\,\mathbf{x} + B\,u, \qquad y = C\,\mathbf{x}$$

$$A = \begin{bmatrix} 0 & 1 & 0 & 0 \\ 0 & 0 & \beta & 0 \\ 0 & 0 & 0 & 1 \\ 0 & 0 & 0 & 0 \end{bmatrix}, \quad B = \begin{bmatrix} 0 \\ 0 \\ 0 \\ 1/J_{\text{barre}} \end{bmatrix}, \quad C = \begin{bmatrix} 1 & 0 & 0 & 0 \end{bmatrix}$$

**Pôles en boucle ouverte :** $\{0,\, 0,\, 0,\, 0\}$ — le système est marginalement stable (quadruple intégrateur).

---

## Méthodologie LQR

### Principe

Le régulateur LQR (Linear Quadratic Regulator) minimise le critère de performance quadratique sur horizon infini :

$$J = \int_0^{\infty} \left(\mathbf{x}^T Q\,\mathbf{x} + u^T R\,u\right) dt$$

La loi de commande optimale est une **rétroaction d'état** :

$$u^*(t) = -K\,\mathbf{x}(t), \qquad K = R^{-1}B^T P$$

où $P$ est l'unique solution symétrique définie positive de l'**équation algébrique de Riccati (ARE)** :

$$A^T P + P A - P B R^{-1} B^T P + Q = 0$$

### Conditions d'existence

- **Commandabilité** : la paire $(A, B)$ doit être commandable — vérifiée analytiquement ($\text{rang}(\mathcal{C}) = 4$).
- **Stabilisabilité** : satisfaite car le système est commandable.
- $Q \succeq 0$, $R \succ 0$.

### Choix des matrices de pondération

| Matrice | Expression | Interprétation |
|---------|-----------|----------------|
| $Q$ | $\text{diag}(100,\;1,\;10,\;1)$ | Priorité élevée sur $r$, modérée sur $\theta$ |
| $R$ | $0{,}001$ | Faible pénalité sur l'effort → réponse rapide |

Le compromis $Q/R$ est réglé selon la **règle de Bryson** : $Q_{ii} = 1/x_{i,\max}^2$, $R = 1/u_{\max}^2$.

### Suivi de référence (précompensation)

Pour suivre un échelon $r^*$ sans erreur statique, on ajoute un gain de précompensation :

$$u = -K\,\mathbf{x} + \bar{N}\,r^*$$

Puisque le point d'équilibre du système est $\mathbf{x}_{ss} = [r^*,\;0,\;0,\;0]^T$ avec $u_{ss} = 0$, on obtient $\bar{N} = K_1$ (premier élément du vecteur de gain).

---

## Structure du projet

```
lqr-ball-beam-control/
├── README.md            ← Ce fichier
├── lqr_design.m         ← Modélisation & synthèse LQR
├── simulate.m           ← Simulation & tracé des résultats
├── requirements.md      ← Prérequis logiciels
└── lqr_results.mat      ← Résultats sauvegardés (généré par lqr_design.m)
```

---

## Résultats attendus

### Performances visées (pour un échelon $r^* = 0{,}5$ m)

| Indicateur | Objectif |
|-----------|---------|
| Temps de réponse à 5 % ($t_r$) | < 5 s |
| Dépassement maximal ($D\%$) | < 10 % |
| Temps de stabilisation ($t_s$) | < 8 s |
| Erreur statique | 0 (régulateur d'état) |

### Allure des courbes

- **$r(t)$** : réponse amortie convergeant vers $r^*$
- **$\theta(t)$** : angle retournant à zéro après transitoire
- **$u(t)$** : couple initial élevé, décroissant vers 0 en régime permanent

---

## Lancement rapide

```matlab
% 1. Synthèse du régulateur
lqr_design

% 2. Simulation et visualisation
simulate
```

---

## Références

1. Ogata, K. (2010). *Modern Control Engineering* (5e éd.). Prentice Hall.
2. Anderson, B. D. O., & Moore, J. B. (1990). *Optimal Control: Linear Quadratic Methods*. Prentice Hall.
3. MathWorks. *Control System Toolbox — lqr*. Documentation MATLAB R2023b.
4. Hauser, J., Sastry, S., & Kokotovic, P. (1992). Nonlinear control via approximate input-output linearization: The ball and beam example. *IEEE TAC*, 37(3), 392–398.
