# ADR 0039 — Eau versée hors des bassins

- **Statut** — acceptée : le responsable a demandé l'eau versée n'importe où
- **Date** — 28 décembre 2026

## Contexte

L'eau n'existe que dans des bassins de 2,4 × 1,6 m ([ADR 0030](0030-volume-of-fluid-for-free-surfaces.md)). Une flaque de 3 mm y tiendrait dans une maille de 13 cm.

## Options examinées

- **Étendre la grille 3D à toute la scène** — garde vagues et jets, mais des millions de mailles pour une flaque.
- **Particules** — souple, mais demande un nouveau solveur et beaucoup de particules pour un film.
- **Nappe à une épaisseur par maille (Saint-Venant)** — des mailles à plat, des solutions exactes pour la vérifier ; ni déferlement, ni eau sous un toit.

## Décision

1. `Shallow` (`physics-fluids`) : Saint-Venant sur sol à relief, qui peut changer ([fiche](../../knowledge/physics/fluid-dynamics/shallow-water.md)).
2. Les pièces posées sont du relief ; l'eau pousse chaque pièce par la pression sur sa surface (`Panels::loads`, `Structures::press`).
3. Le jet est fait de gouttes en chute libre, versées dans la nappe.
4. Bac à sable : touche `J` maintenue, dans toutes les scènes.

## Conséquences

- L'eau des bassins et celle du sol sont deux calculs qui ne se mélangent pas.
- Flottaison, glissement et bascule viennent de la même pression.
- Une paroi plus mince que 5 cm fuit.
