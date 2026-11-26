# Oscillateur harmonique non amorti

**Objectif.** Vérifier une force qui dépend de la position : convergence, stabilité et comportement énergétique, que le champ uniforme ne permet pas de contrôler.

## Équations et unités

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `x`, `v` | Écart à l'équilibre et vitesse | m, m/s |
| `m` | Masse, strictement positive | kg |
| `k` | Raideur, strictement positive | N/m |
| `ω = √(k/m)` | Pulsation propre | rad/s |
| `E = ½ m v² + ½ k x²` | Énergie mécanique | J |

```text
m dv/dt = -k x
dx/dt = v

x(t) = x₀ cos(ωt) + (v₀/ω) sin(ωt)
v(t) = -x₀ ω sin(ωt) + v₀ cos(ωt)
```

## Hypothèses et limites

Mouvement à une dimension, ressort linéaire sans masse, aucun amortissement ni force extérieure. L'énergie `E` est constante dans la solution continue.

## Méthode numérique

Avec [Euler semi-implicite](../numerical-methods/time-integration.md), `a_n = -ω² x_n`.

- **Stabilité** — les oscillations restent bornées si `h ω < 2`.
- **Énergie** — `E` n'est pas conservée exactement : elle oscille autour de sa valeur initiale, sans dérive. La grandeur `E - ½ h k x v` est conservée en arithmétique exacte.
- **Euler explicite**, à titre de contraste — l'énergie est multipliée par `1 + (h ω)²` à chaque pas.
- **Convergence** — ordre un en général. Après un nombre entier de périodes, des erreurs se compensent et l'ordre observé est plus élevé : mesurer la convergence à un autre instant, par exemple au quart de période.

Les valeurs et seuils sont dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `physics-dynamics`, `spring.rs`. Implémenté et vérifié (ressort isotrope, essais à une dimension).

**Sources** — OpenStax, *University Physics, Volume 1*, [oscillateur harmonique](https://openstax.org/books/university-physics-volume-1/pages/15-1-simple-harmonic-motion). E. Hairer, C. Lubich et G. Wanner, *Geometric Numerical Integration*, 2e éd., Springer, 2006.
