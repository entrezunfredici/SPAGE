# État actuel

Document de travail au quotidien. Il est mis à jour à chaque étape **micro**. La documentation générale n'est touchée qu'à une étape **macro**.

| Niveau | Quand | Documents à mettre à jour |
| --- | --- | --- |
| Micro | Une fonction, un test, une correction, un refactoring interne | Ce fichier seulement |
| Macro | Un jalon de la [feuille de route](roadmap.md) se termine, ou une décision durable change l'architecture, une API entre crates ou un format | Ce fichier, puis les documents généraux concernés (README, feuille de route, historique, design, ADR, décisions) |

Exception : une équation, une hypothèse physique ou une tolérance qui change est corrigée tout de suite dans sa fiche ou dans les [cas de référence](../validation/reference-cases.md), pour que le code ne soit jamais validé contre un document faux.

## Jalon en cours : V0.3 — premières collisions

Pas encore commencé. Critère de sortie : voir la [feuille de route](roadmap.md).

- [x] ADR : représentation de plusieurs corps ([ADR 0014](../design/adr/0014-body-representation.md) accepté, révisable)
- [ ] Plusieurs corps simulés ensemble
- [ ] Empêcher les associations de modèles incompatibles
- [ ] Contacts sphère-plan et sphère-sphère
- [ ] Chocs élastiques et inélastiques vérifiés par les bilans
- [ ] Scénarios de collision dans le CLI

**Prochaine étape :** plusieurs corps simulés ensemble, selon les ADR 0014 et [0015](../design/adr/0015-ecs-and-open-shapes.md), après confirmation de la bibliothèque ECS. Objectif de démonstration : un mur frappé qui se brise, atteint à la V0.5.

## Ce qui existe

| Élément | État constaté |
| --- | --- |
| Outils | Rust 1.100.0, fixé par `rust-toolchain.toml`, avec rustfmt et Clippy |
| Workspace | `crates/engine-core`, `crates/physics-dynamics` et `apps/simulation-cli`, dépendance `glam` 0.34.3 |
| Moteur | Particule, gravité uniforme, ressort linéaire, traînées (quadratique et sphère), poussée d'Archimède, flottaison d'une sphère, masse ajoutée, trois intégrateurs à pas fixe (Euler semi-implicite par défaut), validation des entrées et des pas |
| CLI | Scénarios `free-motion`, `free-fall`, `projectile`, `oscillator`, `quadratic-drag`, `sphere-drag`, `water-sink`, `float`, export CSV. Conditions initiales fixées par scénario ; `--dt`, `--steps`, `--mass`, `--integrator` et `--out` réglables |
| Jalons terminés | V0.0, V0.1 et V0.2 (V0.2 en local seulement) |

## Dernières vérifications

- 27 novembre 2026, local (Windows), après la traînée : formatage, Clippy et 51 tests réussis, dont 2 exemples de documentation. Pas encore vérifié en intégration continue.
- Intégration continue : exécution réussie sur le commit `[WIP] core` (`6b775a7`), qui contient `engine-core`.
- Aucun benchmark.

## Notes en cours

- Formes : le responsable du projet y reviendra ; rien n'est décidé ni écrit.
- Flottaison à amortir : probablement surtout par rayonnement de vagues (à confirmer). Piste P1 : Hulme (1982) ; validation : Kramer et al. (2021). La simulation du fluide est planifiée ([ADR 0011](../design/adr/0011-fluid-simulation.md)).

- Avant la V0.3, décider par un ADR comment représenter plusieurs corps, groupables par référentiel, avec un niveau de détail ([ADR 0007](../design/adr/0007-reference-frames-and-simulation-modes.md)).
