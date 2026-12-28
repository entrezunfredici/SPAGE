# ADR 0040 — Deux liquides, bassins qu'on remplit et eau des toits

- **Statut** — acceptée : le responsable a demandé ces trois correctifs
- **Date** — 28 décembre 2026

## Contexte

Le pétrole ne pouvait pas flotter sur l'eau, l'eau versée dans un bassin disparaissait, elle traversait les toits, et les flammes traversaient les pièces.

## Options examinées

**Deux liquides**

- **Deux surfaces suivies séparément** — interface nette et vraies inerties, mais un nouveau solveur de pression à masse volumique variable.
- **Une part de léger portée par le liquide** — réutilise le transport de la chaleur ; juste si les masses volumiques sont proches.

**Toits**

- **Plusieurs épaisseurs par maille, reliées entre elles** — général, mais des échanges verticaux à inventer.
- **Une nappe par étage** — réutilise la nappe du sol ; l'eau change d'étage en gouttes.

## Décision

1. `with_light_liquid`, `add_liquid` et `draw_heat` sur `FreeSurfaceFlow` ([fiche](../../knowledge/physics/fluid-dynamics/two-liquids.md)).
2. Quatre nappes au plus au-dessus du sol, créées quand de l'eau y tombe ([fiche](../../knowledge/physics/fluid-dynamics/shallow-water.md)).
3. Les pièces proches sont des corps immobiles dans l'air du feu, et cachent son rayonnement ([fiche](../../knowledge/physics/chemistry/fire.md)). Remplace, dans l'[ADR 0038](0038-fire-explosions-and-chemistry.md), « l'air du feu ignore les pièces ».

## Conséquences

- Un liquide a de la chaleur ou un second liquide, pas les deux.
- Les flammes ne poussent toujours pas les pièces.
- Une grande plaque juste au-dessus d'un feu double le nombre de pas de l'air : le jeu passe sous le temps réel (6 s simulées en 8,7 s après les accélérations du 28 décembre, 13,7 s avant).
