# ADR 0041 — Deux principes et machines thermiques

- **Statut** — acceptée : demandée par le responsable
- **Date** — 28 décembre 2026

## Contexte

`physics-thermal` connaissait les états de la matière et leurs chaleurs, mais ni travail, ni entropie, ni machine. Le responsable a demandé les transformations, les machines entre deux thermostats et les deux principes.

## Options examinées

- **Un piston simulé dans `physics-fluids`** — proche d'une vraie machine, mais coûteux, et un cycle idéal n'y serait qu'approché.
- **Des bilans exacts d'un gaz à l'équilibre** — formules fermées, vérifiables à l'arrondi près ; pas de vitesse ni de frottement.

## Décision

1. Bilans exacts, dans `physics-thermal` ([fiche](../../knowledge/physics/thermodynamics/heat-engines.md)). Ce que le système reçoit est positif.
2. Travail et chaleur sont calculés chacun par leur formule : le premier principe reste une vérification, pas une définition.
3. `Balance::check` refuse une machine qui viole l'un des principes, et nomme lequel.
4. Une transformation brusque n'a pas de chemin et ne se renverse pas.
5. Scène `machine` dans le bac à sable, sans lien avec les corps du moteur.

## Conséquences

- Pas encore de moteur qui pousse des pièces : il faudra relier la pression du gaz à un corps.
- Pas de gaz réel ni de mélange.
