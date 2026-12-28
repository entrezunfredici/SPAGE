# ADR 0038 — Feu, explosions et réactions chimiques

- **Statut** — acceptée : le responsable a demandé le feu, les explosions, le pétrole et les réactions chimiques
- **Date** — 28 décembre 2026

## Contexte

L'air dilatable ([ADR 0035](0035-expanding-gas-and-bodies-in-air.md)) porte la chaleur mais rien n'y brûle, et il ne connaît pas les ondes de choc.

## Options examinées

**Feu**

- **Cinétique détaillée dans chaque maille** — demande des mailles plus fines que la flamme (moins d'un millimètre).
- **Combustion aussi rapide que le mélange** — choix de FDS, tient sur des mailles grossières.

**Explosion**

- **Formule de souffle appliquée aux pièces** — immédiate, mais ignore les obstacles et les réflexions.
- **Gaz compressible sur grille** — calcule les réflexions ; un nouveau solveur, explicite et court.

**Chimie**

- **Chaleurs et températures inscrites en dur** — rien ne relie combustibles, feu et explosions.
- **Espèces, équilibre et vitesses** — une crate sans dépendance vers les fluides.

## Décision

1. Crate `physics-chemistry` : espèces, réactions, équilibre, vitesses d'Arrhenius ([fiche](../../knowledge/physics/chemistry/reactions.md)).
2. `Flow::with_combustion` et `with_fresh_air` : combustion limitée par le mélange, dans une boîte ouverte ([fiche](../../knowledge/physics/chemistry/fire.md)).
3. `Skin` (`physics-thermal`) : température sous la surface d'une pièce, qui peut se changer en gaz.
4. `Blast`, `Panels` et `Structures::press` : onde de choc et poussée sur les pièces ([fiche](../../knowledge/physics/fluid-dynamics/blast-waves.md)).
5. Bac à sable : chalumeau (`K`) et explosion (`N`) dans toutes les scènes ; scènes `feu`, `petrole` et `explosion` ; choix de la scène dans les menus.

## Conséquences

- Le feu et l'explosion prennent leur énergie des mêmes données chimiques.
- L'air du feu ignore les pièces, pour rester jouable.
- Un pas d'explosion est long : le jeu marque un arrêt.
- Un feu et un souffle n'agissent pas l'un sur l'autre.
