# Deux liquides, et liquide versé dans un bassin

**Objectif.** Un liquide léger flotte sur un autre dans le même bassin (pétrole sur l'eau) ; l'eau versée s'ajoute à un bassin. Modules : `crates/physics-fluids/src/layers.rs`, `apps/sandbox/src/scene/water.rs` ([ADR 0040](../../../design/adr/0040-two-liquids-and-poured-tanks.md)).

## Équations

Le [liquide à surface libre](free-surface.md) porte une part `s` de léger (entre 0 et 1) :

- `∂s/∂t + u·∇s = 0`, au transport près des gouttes ci-dessous ;
- poids `ρ g (1 − s (1 − ρ_l/ρ))`, inertie `ρ` partout (Boussinesq) ;
- séparation : flux vertical `w s_bas (1 − s_haut)` du léger vers le haut, l'autre liquide prenant sa place. `w` (m/s) est la montée des gouttes.

## Hypothèses et limites

- Le léger a l'inertie de l'autre : pour du pétrole sur l'eau (855 et 998 kg/m³), les ondes de l'interface sont 3,8 % plus lentes.
- Une seule viscosité, aucune tension entre les deux liquides, pas d'émulsion. Pas de chaleur en même temps.
- L'interface s'étale sur une à deux mailles.
- `w = 0,1 m/s` dans le bac à sable : gouttes de quelques millimètres, ordre de grandeur de mémoire.

## Méthode

`s` suit le liquide comme l'énergie massique : son volume est conservé. Le bord mobile des corps en crée ou en supprime un peu ; l'écart est rendu là où les deux liquides sont mêlés, en `s (1 − s)`.

**Versement** (`add_liquid`). Le volume remplit la maille visée, puis celles au-dessus. Son élan se partage aux faces selon les masses, sa chaleur dans la maille. Une boîte pleine à 95 % refuse le reste. `draw_heat` prend de la chaleur à la surface.

Verser change la vitesse d'un coup, comme un choc : avant le pas suivant, une projection sans durée la remet à divergence nulle, et le pas se choisit sans tenir compte du précédent. Sans elle, une goutte rapide rendait ce pas négatif (`Diverged`) ou accélérait l'eau voisine.

## Dans le bac à sable

- `petrole` : 27 cm de brut sur 45 cm d'eau. La nappe en feu monte avec le niveau. Le pétrole brûlé n'est pas retiré du bassin (environ 2 mm par minute).
- L'eau versée entre dans `eau`, `ebullition` et `petrole`. Un bassin plein déborde par le côté le plus proche.
- Sur la lave et l'aluminium, elle s'étale, part en vapeur et prend `2,59 MJ/kg` à la surface, sans explosion de vapeur. La lave ralentit alors le jeu : 4 s simulées en 5,4 s (4,4 s sans eau), juste après l'effondrement de départ.
- Au sol, il n'y a que de l'eau : le pétrole ne déborde pas, c'est de l'eau qui sort.

## Cas de référence

Voir [les cas](../../../validation/reference-cases.md#deux-liquides-et-liquide-versé).

## Sources

- Période d'une onde entre deux liquides : relation classique (Lamb, *Hydrodynamics*), **de mémoire, non relue**.
