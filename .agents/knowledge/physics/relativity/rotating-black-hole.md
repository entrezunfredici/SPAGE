# Trou noir en rotation (Kerr, plan équatorial)

**Sources.**

- [M. Abramowicz et P. C. Fragile, *Foundations of Black Hole Accretion Disk Theory*, arXiv:1104.5499](https://arxiv.org/pdf/1104.5499) : horizon (éq. 33), orbite de la lumière (éq. 30), dernière orbite stable (éq. 32), ergosphère (éq. 34). Reprises de Bardeen, Press et Teukolsky (1972), non consulté.
- [S. Teukolsky, *The Kerr Metric*, arXiv:1410.2130](https://arxiv.org/pdf/1410.2130) : vitesse angulaire des orbites circulaires (éq. 9.1).

## Équations

Longueurs en `GM/c²`, `a = J c/(G M²) ∈ [0, 1[`. Rayon de lumière équatorial d'énergie 1 et de paramètre d'impact `b` :
`ṙ² = 1 + (a² − b²)/r² + 2 (b − a)²/r³`, `φ̇ = ((1 − 2/r) b + 2a/r)/(r² − 2r + a²)`.

Ces deux équations sont **tirées ici de la métrique** avec `E` et `L` conservés, sans source relue. Elles sont vérifiées contre une formule indépendante : le rayon qui échappe de justesse frôle l'orbite des photons de l'éq. (30), dans les deux sens.

## Méthode et limites

Runge-Kutta d'ordre 4 sur `r̈`, pas proportionnel à la distance à l'horizon. Plan équatorial seulement (pas de constante de Carter), pas d'orbite de corps massif intégrée, `a = 1` exclu. L'angle diverge à l'horizon (coordonnées de Boyer-Lindquist) : le tracé s'arrête à `1,02 r₊`.

## Cas de référence

Dans `kerr.rs` : rayons à `a = 0` (6 et 3) et près de `a = 1` (1 et 9, 1 et 4) ; capture à `√27` sans rotation ; point le plus proche à `0,02 GM/c²` de l'orbite des photons pour `a = 0 ; 0,5 ; 0,9`.
