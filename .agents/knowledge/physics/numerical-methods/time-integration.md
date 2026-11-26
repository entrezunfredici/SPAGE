# Intégration temporelle

**Objectif.** Calculer la trajectoire d'une particule à partir de sa position, de sa vitesse et de son accélération. La V0.1 utilise Euler semi-implicite dans l'ordre vitesse puis position.

## Mise à jour

`h` est le pas fixe en secondes, `n` l'indice de l'état, `aₙ` l'accélération en m/s² évaluée au début du pas, `vₙ` la vitesse en m/s et `rₙ` la position en mètres. Les états initiaux `r₀` et `v₀` sont fournis par le scénario.

```text
vₙ₊₁ = vₙ + h aₙ
rₙ₊₁ = rₙ + h vₙ₊₁
```

Euler explicite avancerait la position avec `vₙ`. L'ordre de mise à jour est observable dès le premier pas sous une accélération non nulle.

## Erreur et stabilité

Pour une accélération constante et un temps final `T = N h`, la vitesse numérique coïncide en arithmétique exacte avec la solution analytique. La somme des vitesses aux fins de pas donne `r_N = r₀ + T v₀ + 0.5 a (T² + T h)`. L'écart signé de position vaut donc `0.5 a T h`. Il s'agit d'une erreur globale d'ordre un. En chute libre, cet écart est vertical et négatif.

Les premiers cas évoluent sur une durée finie dans l'espace libre. Le pas se choisit en fonction de l'erreur de position admissible. Pour de nouvelles forces, établir les contraintes de stabilité et refaire les essais de convergence sur le modèle correspondant. Le champ uniforme ne suffit pas à vérifier la stabilité d'un système oscillant : l'[oscillateur harmonique](../mechanics/harmonic-oscillator.md) sert à cela.

## Choix de la méthode

Sous accélération constante, Euler semi-implicite et Euler explicite font des erreurs de même amplitude et de signes opposés, et Verlet vitesse serait exact aux arrondis près. L'intérêt d'Euler semi-implicite est son comportement énergétique borné sur les systèmes oscillants, pour un coût d'une évaluation des forces par pas. Comparer les méthodes au jalon V0.2.

**Module** — `physics-dynamics`, `integrator.rs`. Implémenté. Voir la [boucle](../../../design/simulation-loop.md) et les [cas de référence](../../../validation/reference-cases.md).

**Source** — E. Hairer, C. Lubich et G. Wanner, *Geometric Numerical Integration*, 2e éd., Springer, 2006. [Ouvrage de référence](https://link.springer.com/book/10.1007/3-540-30666-8).
