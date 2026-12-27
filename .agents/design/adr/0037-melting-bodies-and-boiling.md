# ADR 0037 — Pièces qui fondent et liquide qui bout

- **Statut** — acceptée : le responsable a demandé d'accélérer la lave, puis la fonte des pièces et l'ébullition
- **Date** — 27 décembre 2026

## Contexte

La lave tournait 2,6 fois trop lentement. Les pièces plongées dans un liquide chaud ne fondaient pas, et l'eau ne bouillait pas ([ADR 0036](0036-states-of-matter.md)).

## Options examinées

**Fonte des pièces**

- **Particules sur grille** ([ADR 0013](0013-transformable-matter.md)) — donne la vraie forme, mais c'est un nouveau solveur.
- **Corps à température uniforme qui rétrécit** — réutilise les corps rigides et le liquide ; la forme reste celle du départ.

**Ébullition**

- **Bulles suivies par la surface libre** — demanderait des mailles bien plus fines que les bulles.
- **Vapeur diluée dans le liquide (modèle à dérive)** — une masse de vapeur par maille, et une vitesse de montée publiée.

**Vitesse de la lave**

- **Moins de précision** — la forme de la lave en dépend.
- **Meilleur préconditionneur du frottement** — même solution, moins d'itérations.

## Décision

1. Frottement préconditionné par des balayages de Gauss-Seidel symétriques et une correction par blocs rigides de 4³ mailles, corps compris. Dans la scène `lave`, le liquide avance un pas sur trois.
2. `Body::with_melting` : la matière au-delà du point de fusion passe au liquide, et le corps rétrécit en gardant ses proportions. Sous un rayon d'une demi-maille, l'appelant le verse (`absorb_body`). `Structures::shrink` et `Simulation::reshape` reportent la nouvelle taille.
3. `LiquidHeat::with_boiling` : vapeur diluée, pression de la profondeur seulement.
4. `LiquidHeat::with_quench` : un corps plus chaud que l'eau suit une courbe d'ébullition publiée (bulles, flux critique, film), car la couche de vapeur est mille fois plus fine que les mailles ([fiche](../../knowledge/physics/thermodynamics/quenching.md)).
5. Scènes `fonte` et `ebullition`, dont les flèches règlent la chaleur du fond.

## Conséquences

- Fondre et bouillir conservent la masse et la chaleur, vérifié par des tests.
- Une pièce soudée à une autre, percée ou dessinée ne fond pas. Rien ne se dépose : le métal qui refroidit fige dans la grille du liquide.
- Une bille de nickel refroidit 12 % plus vite que mesuré tant que le film dure ; la fin de la trempe est trop lente.
- Le jalon M3 (fonte avec sa vraie forme) reste ouvert.
