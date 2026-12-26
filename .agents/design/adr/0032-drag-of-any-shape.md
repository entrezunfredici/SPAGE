# ADR 0032 — Une traînée commune aux gaz et aux liquides

- **Statut** — acceptée : traînée demandée par le responsable pour les deux milieux
- **Date** — 26 décembre 2026

## Contexte

Le liquide de la grille n'est pas visqueux : un corps qui file sous l'eau n'y est pas assez freiné. Hors de la grille, seule la sphère avait une loi suivant le nombre de Reynolds ([ADR 0009](0009-drag-and-validity.md)).

## Options examinées

- **Calculer la couche limite** — juste en principe, mais elle est bien plus fine que les mailles : hors de portée ici.
- **Corrélation par forme** — précise, mais une table par forme et par orientation.
- **Corrélation de Hölzer et Sommerfeld (2008)** — une seule formule pour toute forme et toute orientation, `14 %` d'écart moyen sur 2061 mesures selon Trunk et al. (2021).

## Décision

1. `physics_dynamics::drag_force` : Clift et Gauvin pour une boule, Hölzer et Sommerfeld pour les autres formes simples et leurs assemblages.
2. `ShapeDrag` l'applique hors de la grille, dans un gaz ou un liquide uniforme, avec un courant ou un vent. Il refuse `Re > 2×10⁵`, comme `SphereDrag`.
3. `FreeSurfaceFlow::with_drag` l'applique dans la grille, avec la vitesse du liquide autour du corps, et rend l'impulsion au liquide. Au-delà de `2×10⁵`, le coefficient y reste constant : refuser arrêterait toute la scène. Désactivée par défaut.
4. `physics-fluids` dépend de `physics-dynamics` pour cette seule loi.

## Conséquences

- La grille freine déjà un peu un corps à elle seule : la traînée s'y ajoute, et la vitesse est trop basse sur une grille grossière ([mesures](../../validation/reference-cases.md)).
- Pour un corps qui oscille, la loi reste celle d'un mouvement établi : approximation.
- Rien ne freine la rotation d'un corps dans le liquide.
