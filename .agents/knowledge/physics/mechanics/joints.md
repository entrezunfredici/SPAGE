# Articulations : la rotule

**Objectif.** Tenir un point d'un corps sur un point fixe du monde (pendule) ou sur un point d'un autre corps (chaîne, bras), en laissant les corps tourner librement autour de ce point.

## Équations et unités

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `r_A`, `r_B` | Bras de levier du point depuis chaque centre de masse | m |
| `e = x_A + r_A - (x_B + r_B)` | Écart des deux points (`x_B + r_B` fixe pour un point du monde) | m |
| `v_rel = v_A + ω_A×r_A - v_B - ω_B×r_B` | Vitesse relative des deux points | m/s |
| `K = Σ (1/m) 𝟙 - [r]× I⁻¹ [r]×` | Réponse du point à une impulsion (somme sur les deux corps) | m/(N·s) |
| `P` | Impulsion de la rotule, appliquée en un seul point | N·s |

Une impulsion `P` au point change la vitesse du centre de `P/m` et le moment cinétique de `r × P` (l'opposé pour `B`). Elle change la vitesse relative de `K P`.

À la fin de chaque pas, après les contacts et la rotation du pas :

1. **Positions.** Corriger `e` : déplacement `-K⁻¹ e` réparti en translation `P/m` et en petite rotation `I⁻¹ (r × P)` sur chaque corps. Quelques passages si plusieurs rotules partagent un corps.
2. **Vitesses.** À la position corrigée, impulsion `P = -K⁻¹ v_rel` : la vitesse relative des deux points devient nulle.

Les vitesses ne sont **pas** déduites du déplacement de la correction (ce qui amortirait le mouvement) : la rotule ne travaille pas, comme dans la projection de SHAKE et RATTLE. La force de liaison n'agit que dans la direction qui annule `v_rel`, donc ni moment cinétique ni quantité de mouvement ne sont créés.

## Unités et conventions

SI, repère du monde. Le point d'une rotule est donné dans le monde à la création (`pin_to_world`, `pin_bodies`) : le point du corps qui s'y trouve alors lui reste attaché. Il peut être hors de la forme (le corps est prolongé rigidement jusqu'à lui) : c'est ainsi que se fait un pendule dont la boule est au bout d'un bras sans masse.

## Hypothèses et limites

- **Rotule** : trois degrés de liberté bloqués.
- **Charnière avec le monde** (`hinge_to_world`) : deux rotules, à `point` et à `point + axe` (1 m) ; seule la rotation autour de l'axe reste libre, la vitesse le long de l'axe est supprimée. `hinge_bodies` relie de même deux corps. **Butées** (`set_hinge_limits`) et **moteur** (`set_hinge_motor`) : seulement pour la charnière avec le monde. L'angle se compte depuis l'orientation du corps à la pose, positif autour de l'axe. La butée ramène le corps à la borne par une rotation **autour du pivot** et supprime la vitesse angulaire qui la dépasse (butée inélastique). Le moteur ajoute, par pas, `Δω = clamp(ω_visée - ω, ±τ_max h / I_pivot)` autour de l'axe, avec `I_pivot = a·I·a + m |a × r|²`. Butées et moteur n'existent pas pour `hinge_bodies`. Pas de frottement dans l'articulation.
- **Rotules et contacts** : les impulsions de contact sont résolues d'abord, puis les rotules ; les positions alternent ensuite 6 fois entre séparation des contacts et fermeture des rotules (la dernière est celle des rotules). Pendule contre une sphère fixe : écart du pivot `< 1e-13 m`, pénétration `< 1e-9 m`, aucun gain d'énergie. Les impulsions ne sont pas résolues dans un même système : approximation.
- Le corps doit avoir une forme de contact (les rotules passent par l'étape de contact). Aucune rotule dans un repère non inertiel.
- Un corps articulé **ne s'endort pas**.
- Une rotule ne se casse pas : la rupture des liaisons est dans [structures.md](structures.md).
- Les écarts initiaux (point donné hors de la forme ou rotule posée de travers) sont ramenés à zéro au premier pas, d'un coup.

## Méthode numérique

Gauss-Seidel sur les rotules, au plus 100 passages, arrêt sous `1e-13` m (positions) et `1e-13` m/s (vitesses). Une seule rotule par corps est résolue exactement en un passage ; les chaînes en demandent quelques-uns. La correction de position suit les trois angles du corps par `exp(δθ)·q` normalisé.

Le pas suit l'ordre 2 du reste du moteur (Verlet) : l'erreur d'angle d'un pendule est divisée par 4 quand le pas est divisé par 2 (voir les cas de référence).

## Cas de référence

Dans les [cas de référence](../../../validation/reference-cases.md), section Articulations : période du pendule pesant à `0.1`, `1` et `2` rad, convergence de l'angle, conservation de l'énergie et du pivot, double pendule, corps libres liés.

## Sources

- J.-P. Ryckaert, G. Ciccotti, H. J. C. Berendsen, *Numerical integration of the Cartesian equations of motion of a system with constraints: molecular dynamics of n-alkanes*, J. Comput. Phys. 23 (1977) : SHAKE. Projection de position puis de vitesse (lue par résumé).
- H. C. Andersen, *Rattle: A "velocity" version of the Shake algorithm for molecular dynamics calculations*, J. Comput. Phys. 52 (1983) (lue par résumé).
- D. Baraff, *Rigid Body Simulation II*, cours SIGGRAPH 1997 : impulsion en un point d'un corps, matrice de réponse (voir [contacts.md](contacts.md)).
- Période du pendule pesant et intégrale elliptique complète de première espèce : `T = 4 K(sin(θ₀/2)) / k`, `k² = m g L / I_pivot`, `K` calculé par la moyenne arithmético-géométrique (M. Abramowitz, I. Stegun, *Handbook of Mathematical Functions*, 17.6).

Le moment d'application des rotules (après les contacts, sans résolution commune) est un choix du projet, sans source consultée.

**Module** — `engine-core` : `joint.rs`, `simulation.rs`. Implémenté.
