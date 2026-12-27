# ADR 0034 — Gaz : l'air lent et sa chaleur d'abord

- **Statut** — acceptée : le responsable a demandé de commencer par l'air
- **Date** — 26 décembre 2026
- **Suite** — limites de température et d'objets levées par l'[ADR 0035](0035-expanding-gas-and-bodies-in-air.md)

## Contexte

Les liquides sont faits. Deux familles de gaz sont possibles : l'air lent (vent, convection), et le gaz compressible (chocs, explosions, gaz sous pression). Les états de la matière, prévus ensuite, ont besoin d'une chaleur transportée par un fluide.

## Options examinées

- **Boussinesq sur la grille de F1** — références nombreuses, solveur de pression direct conservé ; limité à une trentaine de degrés dans l'air.
- **Bas nombre de Mach à masse volumique variable** — permet le feu et la fumée chaude, mais la pression demande un solveur à coefficients variables.
- **Gaz compressible** — chocs et gaz sous pression, mais nouveau solveur et pas limité par la vitesse du son : inadapté à l'air d'une pièce.

## Décision

1. Boussinesq, dans `Flow` : `with_heat`, `set_heat_source`, `temperature`, `wall_heat` ([fiche](../../knowledge/physics/fluid-dynamics/natural-convection.md)).
2. Par défaut, aucune approximation de plus. Deux options pour les maillages grossiers : transport borné (`Heat::bounded`) et tourbillons de sous-maille (`with_subgrid`).
3. Pas de seconde grandeur transportée pour la fumée : des grains suivis par `Flow::velocity_at` suffisent à montrer l'air.
4. Le gaz compressible reste à décider, ainsi que la masse volumique variable.

## Conséquences

- Un écoulement sans température donne les mêmes résultats qu'avant.
- Pas de feu : il faudra la masse volumique variable.
- Les objets n'arrêtent pas l'air et l'air ne les pousse pas : un objet rend la boîte irrégulière, ce que le solveur direct ne sait pas traiter. La loi de traînée ([ADR 0032](0032-drag-of-any-shape.md)) reste utilisable séparément.
- La température n'est pas encore portée par `FreeSurfaceFlow` : la lave reste sans chaleur.
