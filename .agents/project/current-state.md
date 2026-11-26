# État actuel

Document de travail au quotidien. Il est mis à jour à chaque étape **micro**. La documentation générale n'est touchée qu'à une étape **macro**.

| Niveau | Quand | Documents à mettre à jour |
| --- | --- | --- |
| Micro | Une fonction, un test, une correction, un refactoring interne | Ce fichier seulement |
| Macro | Un jalon de la [feuille de route](roadmap.md) se termine, ou une décision durable change l'architecture, une API entre crates ou un format | Ce fichier, puis les documents généraux concernés (README, feuille de route, historique, design, ADR, décisions) |

Exception : une équation, une hypothèse physique ou une tolérance qui change est corrigée tout de suite dans sa fiche ou dans les [cas de référence](../validation/reference-cases.md), pour que le code ne soit jamais validé contre un document faux.

## Jalon en cours : V0.2 — forces dépendant de l'état

En cours. Critère de sortie : voir la [feuille de route](roadmap.md).

- [x] Moteur central et grandeurs typées
- [x] Calculer la force à partir de l'état (gravité, ressort)
- [x] Oscillateur harmonique : convergence au quart de période, énergie, grandeur conservée
- [ ] Fiche et cas de référence pour la traînée
- [ ] Traînée implémentée et vérifiée
- [ ] Comparaison d'intégrateurs
- [x] Scénario `oscillator` dans le CLI
- [ ] Scénario de traînée dans le CLI

**Prochaine étape :** la fiche de la traînée et ses cas de référence.

## Ce qui existe

| Élément | État constaté |
| --- | --- |
| Outils | Rust 1.100.0, fixé par `rust-toolchain.toml`, avec rustfmt et Clippy |
| Workspace | `crates/engine-core`, `crates/physics-dynamics` et `apps/simulation-cli`, dépendance `glam` 0.34.3 |
| Moteur | Particule, gravité uniforme, ressort linéaire, Euler semi-implicite à pas fixe, validation des entrées et des pas |
| CLI | Scénarios `free-motion`, `free-fall`, `projectile`, `oscillator`, export CSV. Conditions initiales fixées par scénario ; `--dt`, `--steps`, `--mass` et `--out` réglables |
| Jalons terminés | V0.0 et V0.1 |

## Dernières vérifications

- 26 novembre 2026, local (Windows), après la création d'`engine-core` : formatage, Clippy et 17 tests réussis, dont 2 exemples de documentation.
- Intégration continue : dernière exécution vérifiée sur le commit `init`, antérieur à `engine-core`.
- Aucun benchmark.

## Notes en cours

- L'intégrateur reçoit une accélération déjà calculée ; une méthode comme Verlet devra la réévaluer en cours de pas.
- Avant la V0.3, décider par un ADR comment représenter plusieurs corps, groupables par référentiel, avec un niveau de détail ([ADR 0007](../design/adr/0007-reference-frames-and-simulation-modes.md)).
