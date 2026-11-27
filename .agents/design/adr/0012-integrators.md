# ADR 0012 — Choix de l'intégrateur

- **Statut** — accepté
- **Date** — 27 novembre 2026

## Contexte

Le noyau n'utilisait qu'Euler semi-implicite, avec une accélération évaluée une fois. Des méthodes plus précises évaluent les forces plusieurs fois par pas.

## Options examinées

Euler explicite, Euler semi-implicite et Verlet vitesse, comparés dans la [fiche](../../knowledge/physics/numerical-methods/time-integration.md). Des méthodes d'ordre supérieur n'ont pas été étudiées.

## Décision

Un type `Integrator` propose les trois méthodes et reçoit l'accélération comme une fonction de l'état. Euler semi-implicite reste le défaut ; `Simulation::with_integrator` en choisit une autre. Les domaines de validité sont contrôlés à chaque évaluation. La fonction publique `semi_implicit_euler` est remplacée.

## Conséquences

Les résultats par défaut sont inchangés. Verlet coûte deux évaluations par pas ; réutiliser la seconde au pas suivant est possible pour les forces ne dépendant que de la position, si des mesures le justifient. Le choix automatique d'une méthode par mode (SimulMax, Optimix) reste à définir.

## Révision du 27 novembre 2026

**Verlet vitesse devient le défaut**, à la demande de l'auteur. Raison : avec Euler semi-implicite, un rebond s'écartait de `14.7 mm` de la solution exacte à `h = 1 ms`, contre `0.012 mm` avec Verlet. Coût : deux évaluations des forces par pas. Les trois méthodes restent disponibles, et les cas de référence propres à Euler semi-implicite le demandent explicitement.
