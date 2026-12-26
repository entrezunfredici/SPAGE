# ADR 0031 — F3 : corps et pression résolus ensemble

- **Statut** — acceptée : le responsable a validé la grille et le passage à F3, la piste étant annoncée
- **Date** — 26 décembre 2026

## Contexte

F3 demande une action réciproque entre le liquide de l'[ADR 0030](0030-volume-of-fluid-for-free-surfaces.md) et des corps rigides. Critère de sortie : la sphère flottante de Kramer et al. (2021).

## Options examinées

- **L'un après l'autre** — le liquide calcule la pression autour d'un corps au mouvement donné, puis le corps répond. Simple, mais la masse ajoutée arrive avec un pas de retard : on s'attend à une instabilité pour un corps léger. Non essayé.
- **Ensemble** (Batty, Bertails et Bridson, 2007) — la réponse du corps entre dans l'équation de la pression. Même grille, matrice symétrique, corps légers admis.
- **Particules de bord** — propres aux méthodes à particules, écartées par l'ADR 0030.

## Décision

1. Résolution d'ensemble, dans `physics-fluids` : un `Body` y suffit pour flotter, sans simulation.
2. `physics-coupling` relie ce liquide aux corps d'une `Simulation` (`Floating`), qui garde ses lois et ses contacts. `physics-fluids` n'en dépend pas.
3. Contacts : le liquide et la simulation refont le pas jusqu'à trouver la même vitesse (accélération d'Aitken). Un solveur commun n'est pas nécessaire. *Révisé le 26 décembre 2026 : la première version ignorait les contacts pendant un pas.*

## Conséquences

- Poussée et masse ajoutée viennent du calcul : les lois simplifiées restent pour Optimix et ne se cumulent pas avec lui.
- Deux règles du projet, sans source, traitent la surface contre la coque ([fiche](../../knowledge/physics/fluid-dynamics/floating-bodies.md)).
- Sans viscosité, pas de traînée calculée : elle vient d'une loi, voir l'[ADR 0032](0032-drag-of-any-shape.md).
