# Chute libre et projectile sans traînée

**Objectif.** Vérifier le mouvement d'une particule sous l'effet d'un champ de gravité uniforme.

## Équations et conventions

Dans le repère du projet, `+z` pointe vers le haut. `g` désigne l'intensité positive du champ, en m/s². Dans le modèle, la force de gravité est `(0, 0, -m g)` en newtons, ce qui donne `a = (0, 0, -g)` quelle que soit la masse. Les scénarios de référence fixent `g = 9.81 m/s²`.

Pour une position initiale `r₀` en mètres et une vitesse initiale `v₀` en m/s à `t = 0 s`, la solution continue est

```text
v(t) = v₀ + a t
r(t) = r₀ + v₀ t + 0.5 a t²

z(t) = z₀ + v₀z t - 0.5 g t²
v_z(t) = v₀z - g t
```

Les composantes horizontales de la vitesse restent constantes. Une vitesse initiale horizontale nulle donne un mouvement purement vertical.

## Domaine de validité

Le champ est constant sur la zone et la durée étudiées. Le référentiel local est traité comme inertiel. La particule est ponctuelle et évolue sans traînée, contact, sol ni interaction avec d'autres particules. La hauteur zéro désigne l'origine verticale du repère.

La méthode est [Euler semi-implicite](../numerical-methods/time-integration.md). Vérifier le sens de la gravité, la vitesse, l'erreur verticale et sa convergence. Le projectile contrôle aussi les composantes horizontales. Les valeurs et les seuils sont détaillés dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `physics-dynamics`. Implémenté pour une particule sous gravité uniforme ou sans force.

**Sources** — OpenStax, *University Physics, Volume 1*. [Chute libre](https://openstax.org/books/university-physics-volume-1/pages/3-5-free-fall), [mouvement d'un projectile](https://openstax.org/books/university-physics-volume-1/pages/4-3-projectile-motion).
