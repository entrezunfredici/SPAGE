# Traînée dans un fluide au repos

**Objectif.** Modéliser une force qui s'oppose au mouvement dans un fluide, avec le régime qui convient à l'objet.

## Équations et unités

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `v` | Vitesse par rapport au fluide | m/s |
| `m` | Masse, strictement positive | kg |
| `ρ`, `μ` | Masse volumique et viscosité dynamique du fluide | kg/m³, Pa·s |
| `d` | Diamètre de la sphère | m |
| `A = π d²/4` | Section frontale | m² |
| `C_D` | Coefficient de traînée | sans unité |
| `Re = ρ \|v\| d / μ` | Nombre de Reynolds | sans unité |
| `c` | Coefficient quadratique constant (`c = ½ ρ C_D A`) | kg/m |

```text
F = -½ ρ C_D A |v| v
```

## Choisir le modèle

Le nombre de Reynolds compare l'inertie du fluide à sa viscosité. `C_D` en dépend :

| Régime | `Re` | Comportement de la force |
| --- | --- | --- |
| Visqueux (Stokes) | très inférieur à 1 | `F = -3π μ d v`, linéaire |
| Intermédiaire | de 1 à environ 1000 | ni linéaire ni quadratique |
| Inertiel | environ 1000 à 2×10⁵ | `C_D` varie peu : force presque quadratique |

| Objet | Modèle du moteur |
| --- | --- |
| Sphère lisse, `Re ≤ 2×10⁵` | `SphereDrag` : suit `Re`, sans seuil entre les régimes |
| Autre forme dont `C_D` est connu (mesure, table) en régime inertiel | `QuadraticDrag` avec `c` fourni |
| Autre forme à bas `Re`, sphère au-delà de `2×10⁵` | non modélisé |

## Sphère : corrélation de Clift et Gauvin

```text
C_D = 24/Re (1 + 0.152 Re^0.677) + 0.417 / (1 + 5070 Re^-0.94),   Re ≤ 2×10⁵
```

Elle tend vers la loi de Stokes quand `Re → 0`. C'est un ajustement empirique sur des mesures : son erreur par rapport à l'expérience n'est pas évaluée ici. Au-delà de `2×10⁵`, le moteur **refuse le pas** (`OutOfValidity`) au lieu d'extrapoler ; le contrôle porte sur l'état au début de chaque pas.

## Coefficient constant : solutions analytiques

**Chute verticale sans vitesse initiale** — `v_L = √(m g / c)` :

```text
v_z(t) = -v_L tanh(g t / v_L)
z(t)   = z₀ - (v_L² / g) ln cosh(g t / v_L)
```

**Freinage en ligne droite sans gravité** — `v₀ > 0` :

```text
v(t) = v₀ / (1 + (c/m) v₀ t)
x(t) = x₀ + (m/c) ln(1 + (c/m) v₀ t)
```

Ces solutions se vérifient par substitution dans `m dv/dt = ΣF`.

## Hypothèses et limites

Particule ponctuelle pour le mouvement, fluide au repos, uniforme et illimité, écoulement établi, sphère lisse pour `SphereDrag`. La [poussée d'Archimède](buoyancy.md) est un modèle séparé, à ajouter quand elle compte. La masse ajoutée n'est pas modélisée : les transitoires sont faux quand l'objet n'est pas bien plus dense que le fluide. Ni portance, ni rotation, ni vent, ni déformation des gouttes, ni effets de compressibilité. La masse et le diamètre sont fournis séparément : leur cohérence est à la charge de l'appelant.

## Méthode numérique

[Euler semi-implicite](../numerical-methods/time-integration.md) évalue la traînée avec la vitesse du début du pas. Convergence d'ordre un.

- **Stabilité, coefficient constant** — sans autre force : `v_{n+1} = v_n (1 - h c |v_n| / m)`. Décroissance sans changement de signe si `h c |v| / m < 1`, divergence au-delà de 2.
- **Stabilité, petites sphères** — le temps de réponse en régime visqueux est `τ = m / (3π μ d)` ; il faut `h < 2τ`. Pour une gouttelette d'eau de 10 µm dans l'air, `τ ≈ 0.3 ms` : un pas de 10 ms diverge.
- Le moteur ne refuse pas un pas trop grand.

Les valeurs et seuils sont dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `physics-dynamics`, `drag.rs` et `sphere_drag.rs`. Implémenté.

**Sources** — OpenStax, *University Physics, Volume 1*, [6.4 Drag Force and Terminal Speed](https://openstax.org/books/university-physics-volume-1/pages/6-4-drag-force-and-terminal-speed). Corrélation : [documentation de la bibliothèque `fluids`](https://fluids.readthedocs.io/fluids.drag.html), qui l'attribue à R. Clift et W. H. Gauvin, *Proc. Chemeca*, 1970 (article original non consulté).
