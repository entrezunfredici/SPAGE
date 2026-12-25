# ADR 0029 — F1 : grille décalée et projection de pression

- **Statut** — acceptée (approche proposée au responsable, qui a demandé de commencer F1 le 25 décembre 2026), révisable
- **Date** — 25 décembre 2026

## Contexte

L'[étude F0](../../knowledge/physics/fluid-dynamics/method-study.md) n'avait pas tranché. Le responsable ouvre les fluides : F1, puis F2 et F3, puis les états de la matière. Le jalon M1 reste en cours de validation.

## Options examinées

- **Grille décalée et projection** — solutions exactes nombreuses, ordre mesurable, `f64` et déterminisme faciles ; boîte bornée, surface libre à ajouter.
- **Particules (SPH)** — surface libre naturelle, mais validation fine plus difficile ; articles décisifs non lus.
- **Boltzmann sur réseau** — sources insuffisantes.

Pour la pression : une méthode itérative (gradient conjugué, multigrille) accepte des formes quelconques mais demande une tolérance ; la résolution directe par vecteurs propres est exacte et simple, mais réservée à une boîte pleine.

## Décision

1. Une crate `physics-fluids`, qui dépend de `engine-core` pour `Compute` et les vecteurs. Le cœur n'est pas modifié.
2. Pour F1 : grille décalée d'ordre 2 qui conserve l'énergie, Runge-Kutta d'ordre 3 avec projection à chaque étage, résolution directe de la pression ([fiche](../../knowledge/physics/fluid-dynamics/incompressible-flow.md)).
3. **Rien n'est décidé pour F2 et F3.** Le choix entre grille avec suivi de surface, particules et hybride se fera après lecture des articles listés par l'étude. *(F2 : voir l'[ADR 0030](0030-volume-of-fluid-for-free-surfaces.md).)*

## Conséquences

- Une référence vérifiée existe pour contrôler un autre solveur de fluide, à particules par exemple.
- Une surface libre ou un objet plongé rend la boîte irrégulière : la résolution directe de la pression ne suffira plus.
- Le pas est limité par la viscosité (`h²`) : un fluide très visqueux sur maillage fin coûte cher.
- Turbulence, entrées et sorties, affichage : non faits.
