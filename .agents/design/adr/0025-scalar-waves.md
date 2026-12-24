# ADR 0025 — Un solveur d'ondes commun

- **Statut** — acceptée (validée par le responsable le 24 décembre 2026)
- **Date** — 24 décembre 2026

## Contexte

Le responsable demande les ondes, comme base de la lumière, des ondes électromagnétiques, du son et des vagues. La feuille de route ne prévoyait pas ce chantier, et le jalon M1 est encore ouvert.

## Options examinées

- **Un solveur par domaine** (son, électromagnétisme, vagues) — chacun complet, mais quatre fois le même calcul, et trois domaines à ouvrir d'un coup.
- **Équations de Maxwell d'abord** — polarisation et 3D exactes, mais inutilisables pour le son et les vagues.
- **Une équation scalaire commune**, à inertie et raideur variables — couvre la propagation, la réflexion et la réfraction des quatre domaines, dans des limites connues.

## Décision

1. Une crate `physics-waves`, qui dépend de `engine-core` pour `Compute` et les vecteurs. Le cœur n'est pas modifié.
2. L'équation `a (∂²u/∂t² + γ ∂u/∂t) = ∇·(b ∇u) + s` sur grille régulière, schéma explicite d'ordre 2 ([fiche](../../knowledge/physics/waves/linear-waves.md)).
3. Un domaine n'apporte que son `Medium`. Ce que l'équation scalaire ne sait pas faire aura son propre solveur, décidé le moment venu : Maxwell pour la polarisation, F2 pour les vagues à surface libre.

## Conséquences

- Ce solveur n'ouvre pas le chantier des fluides : les vagues longues sont une ligne de paramètres, sans fluide simulé.
- Il n'éclaire pas une scène : à la longueur d'onde de la lumière visible, la grille serait démesurée. L'[ADR 0005](0005-rendering-and-light.md) reste entier.
- Le coût croît comme `1/dx⁴` en 3D (nœuds et pas de temps).
- Couplage avec les corps et affichage : non faits.
