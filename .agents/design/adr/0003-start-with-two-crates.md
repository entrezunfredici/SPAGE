# ADR 0003 — Démarrer avec deux crates

- **Statut** — accepté, remplacé pour `engine-core` par l'[ADR 0006](0006-central-engine.md)
- **Date** — 26 novembre 2026

## Contexte

La première cible prévoyait trois crates de bibliothèque (`foundation`, `engine-core`, `physics-dynamics`) et un CLI pour simuler une particule. Aucune n'a encore de code, et leurs frontières ne peuvent pas être vérifiées sur un usage réel. Les règles du projet demandent de ne pas créer de crate sans besoin vérifié.

## Options examinées

Créer les trois bibliothèques dès le départ fixe tôt les frontières, au prix d'API publiques conçues sans usage. Une seule crate est la plus simple, mais laisse le CLI se mêler au solveur. Deux crates préservent la frontière qui compte dès maintenant : le calcul d'un côté, les entrées-sorties de l'autre.

## Décision

Démarrer avec `crates/physics-dynamics` et `apps/simulation-cli`. Dans `physics-dynamics`, séparer par modules l'état et les forces, l'intégrateur, et la simulation (temps, état courant, validation du pas).

Extraire une crate quand un besoin apparaît :

- `foundation` quand une deuxième crate de bibliothèque a besoin des mêmes types ;
- `engine-core` quand il faut orchestrer plusieurs solveurs ou systèmes (au plus tard avec les collisions).

## Conséquences

Moins de code de liaison au démarrage. L'extraction ultérieure demandera de déplacer des modules et d'ajuster des imports. L'architecture cible du [README](../../../README.md) reste inchangée.
