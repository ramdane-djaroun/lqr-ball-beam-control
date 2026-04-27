# Prérequis logiciels

## MATLAB

| Paramètre | Valeur recommandée |
|-----------|-------------------|
| Version minimale | **R2021b** |
| Version testée | R2023b |
| Édition | Standard ou supérieure |

> Les fonctions `lqr`, `ctrb`, `obsv`, `margin`, `bode`, `pzmap`, `exportgraphics`
> sont utilisées. `exportgraphics` requiert R2020a minimum.

---

## Toolboxes requises

| Toolbox | Usage dans ce projet | Obligatoire |
|---------|---------------------|-------------|
| **Control System Toolbox** | `lqr`, `ss`, `bode`, `margin`, `pzmap`, `ctrb`, `obsv` | **Oui** |
| **Simulink** | Non utilisé (simulation par `ode45`) | Non |
| Optimization Toolbox | Non utilisé | Non |

### Vérification dans MATLAB

```matlab
% Lister les toolboxes installées et disponibles
ver

% Vérifier la disponibilité de Control System Toolbox spécifiquement
license('test', 'Control_Toolbox')
% → 1 si disponible, 0 sinon
```

---

## Fonctions MATLAB utilisées

| Fonction | Toolbox | Description |
|----------|---------|-------------|
| `lqr` | Control System | Résout ARE et retourne gain K |
| `ctrb` | Control System | Matrice de commandabilité |
| `obsv` | Control System | Matrice d'observabilité |
| `ss` | Control System | Crée un objet état-espace |
| `margin` | Control System | Marges de stabilité |
| `bode` | Control System | Diagramme de Bode |
| `pzmap` | Control System | Carte pôles/zéros |
| `ode45` | MATLAB (intégré) | Intégration numérique RK4(5) |
| `eig` | MATLAB (intégré) | Valeurs propres |
| `rank` | MATLAB (intégré) | Rang matriciel |
| `exportgraphics` | MATLAB ≥ R2020a | Export figures en PDF |

---

## Configuration recommandée

```matlab
% Réglage de la précision d'affichage
format long g

% Tolérance pour le calcul du rang
% (modifiable si matrices mal conditionnées)
tol_rang = 1e-10;
rank(M, tol_rang)
```

---

## Environnement de développement

| Outil | Version | Notes |
|-------|---------|-------|
| MATLAB | R2021b – R2023b | Testé sur Windows 11 |
| Système d'exploitation | Windows 10/11, Linux, macOS | Compatible cross-platform |
| Résolution écran | ≥ 1366×768 | Pour l'affichage des figures |

---

## Installation de la Control System Toolbox (si absente)

1. Ouvrir MATLAB → menu **Home** → **Add-Ons** → **Get Add-Ons**
2. Rechercher `Control System Toolbox`
3. Cliquer **Install**
4. Relancer MATLAB

Ou via la ligne de commande MATLAB (nécessite un compte MathWorks) :

```matlab
matlab.addons.install('Control System Toolbox')
```

---

## Compatibilité Octave

Ce projet n'a **pas** été testé sous GNU Octave.
La fonction `exportgraphics` n'est pas disponible dans Octave.
Pour une compatibilité Octave, remplacer par :

```matlab
% Remplacer exportgraphics(fig, 'fichier.pdf', ...) par :
print(fig, 'fichier', '-dpdf', '-r150')
```

La Control System Toolbox d'Octave (`control` package) supporte `lqr`, `ctrb`, `obsv`.
