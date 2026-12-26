# ADR 0030 — F2 : fraction de volume sur grille, une seule phase

- **Statut** — acceptée : retenue par l'assistant pour F2, puis validée par le responsable, qui a demandé de passer à F3
- **Date** — 25 décembre 2026

## Contexte

L'[ADR 0029](0029-grid-projection-for-flows.md) laissait ouvert le choix pour F2 et F3 : grille avec suivi de surface, particules, ou hybride. Critère de sortie de F2 : un cas publié avec mesures, et la conservation de la masse.

## Options examinées

- **Fraction de volume sur la grille de F1** — volume conservé, ordre mesurable sur des solutions exactes, méthode décrite en détail par une source lue. Boîte bornée ; nappes et gouttes plus fines qu'une demi-maille mal rendues.
- **Particules (SPH)** — éclaboussures et domaine ouvert naturels. La revue de Violeau et Rogers et l'article DFSPH n'ont pas été lus : rien ne permet d'annoncer une précision.
- **Hybride (FLIP)** — proche des particules sur grille prévues pour la fusion ([ADR 0013](0013-transformable-matter.md)). Aucune mesure de précision sur des vagues trouvée dans les sources ouvertes.
- **Ensemble de niveau** — perd du volume aux petites échelles, selon l'[étude F0](../../knowledge/physics/fluid-dynamics/method-study.md).

Et une ou deux phases : simuler aussi l'air rend les bulles justes, mais ajoute un rapport de densité de 1000 et un calcul sur toute la boîte. Le vide suffit pour les vagues et la flottaison.

## Décision

1. Fraction de volume et une seule phase, dans `physics-fluids`, à côté du solveur de F1 ([fiche](../../knowledge/physics/fluid-dynamics/free-surface.md)).
2. Liquide sans viscosité : aux échelles visées, elle agit peu sur les vagues ; mal posée à la surface, elle donnerait un amortissement faux.
3. Le pas de temps est choisi par le solveur : les chocs le rendent imprévisible pour l'appelant.
4. Pour F3, piste à étudier : le couplage de Batty et al., qui garde la même grille et une matrice symétrique. *(Retenu : [ADR 0031](0031-coupled-pressure-for-floating-bodies.md).)*

## Conséquences

- F1 et F2 partagent la grille ; la résolution directe de F1 est remplacée par un gradient conjugué.
- La fusion demandera de la viscosité et une chaleur transportée : ce solveur ne la couvrait pas (viscosité ajoutée depuis, [ADR 0033](0033-viscosity-and-surface-tension.md)). Le choix de l'ADR 0013 n'est ni confirmé ni écarté.
- Le bord d'une planète ou d'un océan ouvert reste hors de portée d'une grille bornée.
