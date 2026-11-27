# Intégration temporelle

**Objectif.** Calculer la trajectoire d'une particule à partir de sa position, de sa vitesse et d'une accélération `a(r, v, t)`.

## Méthodes

`h` est le pas fixe en s, `n` l'indice de l'état, `r` en m, `v` en m/s, `a` en m/s². `aₙ = a(rₙ, vₙ, tₙ)`.

```text
Euler explicite      rₙ₊₁ = rₙ + h vₙ
                     vₙ₊₁ = vₙ + h aₙ

Euler semi-implicite vₙ₊₁ = vₙ + h aₙ            (défaut)
(symplectique)       rₙ₊₁ = rₙ + h vₙ₊₁

Verlet vitesse       rₙ₊₁ = rₙ + h vₙ + ½ h² aₙ
                     ṽ    = vₙ + h aₙ            (vitesse prédite)
                     aₙ₊₁ = a(rₙ₊₁, ṽ, tₙ₊₁)
                     vₙ₊₁ = vₙ + ½ h (aₙ + aₙ₊₁)
```

## Comparaison mesurée

| Méthode | Ordre | Évaluations par pas | Oscillateur, 10 périodes à `h = 0.01 s` | Chute libre, écart à `T = 2 s` |
| --- | --- | --- | --- | --- |
| Euler explicite | 1 | 1 | énergie multipliée par 51.4 | +0.0981 m |
| Euler semi-implicite | 1 | 1 | énergie bornée, écart max 3.2 % | -0.0981 m |
| Verlet vitesse | 2 | 2 | écart max 0.1 % | exact aux arrondis |

Valeurs calculées en Python avant l'implémentation et vérifiées par les tests. Aucun temps de calcul n'a été mesuré.

## Choisir

- **Euler semi-implicite** (défaut) : peu coûteux, énergie bornée sur les oscillateurs.
- **Verlet vitesse** : bien plus précis à pas égal, pour deux évaluations des forces.
- **Euler explicite** : seulement comme point de comparaison.

## Forces dépendant de la vitesse

La forme généralisée de Störmer-Verlet (Hairer et al., éq. 1.24) est implicite en vitesse. Le moteur emploie à la place une prédiction explicite `ṽ = vₙ + h aₙ`, qui correspond au paramètre `λ = 1` du schéma GW(λ) de Besold et al. Ces auteurs ne donnent pas son ordre : sur la chute avec traînée quadratique, l'ordre deux est **observé** ici (rapports d'erreur proches de 4), alors que `λ = ½` ne donne que l'ordre un. La symplecticité et la conservation d'énergie de Verlet ne sont pas garanties dans ce cas.

## Erreur et stabilité

Pour une accélération constante et `T = N h`, la vitesse des trois méthodes est exacte en arithmétique exacte ; Euler semi-implicite donne `r_N = r₀ + T v₀ + 0.5 a (T² + T h)`. Les limites de stabilité dépendent du modèle : voir les fiches [oscillateur](../mechanics/harmonic-oscillator.md), [traînée](../mechanics/drag.md) et [poussée](../mechanics/buoyancy.md), établies pour Euler semi-implicite. Elles ne sont pas toutes vérifiées pour les autres méthodes. Le pas est fixe et le moteur ne refuse pas un pas trop grand.

**Module** — `engine-core`, `integrator.rs`. Implémenté. Voir la [boucle](../../../design/simulation-loop.md) et les [cas de référence](../../../validation/reference-cases.md).

**Sources**

- E. Hairer, C. Lubich, G. Wanner, « Geometric numerical integration illustrated by the Störmer–Verlet method », *Acta Numerica* 12, 2003, éq. 1.5, 1.8, 1.9 et 1.24 ([copie universitaire](https://tlakoba.w3.uvm.edu/math337/paper_VerletReview.pdf), 12 premières pages consultées).
- G. Besold, I. Vattulainen, M. Karttunen, J. Polson, « Towards better integrators for dissipative particle dynamics simulations », *Phys. Rev. E* 62, 2000 ([arXiv](https://arxiv.org/abs/cond-mat/0010219)).

## Rebonds

Pour un rebond, l'erreur dominante est celle du vol libre : à `h = 1 ms` sur 2 s, `14.7 mm` en Euler (explicite ou semi-implicite) contre `0.012 mm` en Verlet, qui reste d'ordre 2. Employer Verlet quand la trajectoire d'un rebond compte.
