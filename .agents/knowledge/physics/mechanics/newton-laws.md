# Lois de Newton et translation

**Objectif.** Décrire le mouvement d'une particule ponctuelle de masse constante dans un référentiel inertiel, ou traité comme tel à l'échelle de la simulation.

## Équations et unités

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `t` | Temps simulé | s |
| `r`, `v`, `a` | Position, vitesse et accélération | m, m/s, m/s² |
| `m` | Masse inertielle, strictement positive | kg |
| `Fᵢ` | Une force externe exercée sur la particule | N = kg·m/s² |
| `p = m v` | Quantité de mouvement | kg·m/s |

La première loi donne une vitesse constante si la résultante des forces est nulle. La deuxième donne `dp/dt = ΣFᵢ`, soit `a = ΣFᵢ / m` lorsque la masse est constante. La cinématique donne `dr/dt = v`.

La troisième loi relie deux forces opposées exercées sur deux corps différents lors d'une interaction newtonienne. Le scénario V0.1 traite la source du champ de gravité comme extérieure au système simulé. La quantité de mouvement de la particule varie sous l'effet de ce champ.

## Hypothèses et validation

Le modèle utilise un repère cartésien direct, avec `+z` vers le haut, et des vitesses dans le domaine newtonien. Fournir une position et une vitesse initiales finies. Les premiers scénarios évoluent dans l'espace libre, sans contact ni rotation.

La [méthode d'intégration](../numerical-methods/time-integration.md) fait évoluer position et vitesse. Le [cas de mouvement libre](../../../validation/reference-cases.md) vérifie la vitesse constante et le déplacement sur chaque axe. La [chute libre](free-fall.md) vérifie l'effet d'une force externe uniforme.

**Module** — `physics-dynamics`. Somme des forces dans `engine-core` ; implémenté pour une particule.

**Source** — OpenStax, *University Physics, Volume 1*, chap. 5. [Première loi](https://openstax.org/books/university-physics-volume-1/pages/5-2-newtons-first-law), [deuxième loi](https://openstax.org/books/university-physics-volume-1/pages/5-3-newtons-second-law), [troisième loi](https://openstax.org/books/university-physics-volume-1/pages/5-5-newtons-third-law).
