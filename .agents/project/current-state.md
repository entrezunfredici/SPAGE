# État actuel

Document de travail au quotidien. Il est mis à jour à chaque étape **micro**. La documentation générale n'est touchée qu'à une étape **macro**.

| Niveau | Quand | Documents à mettre à jour |
| --- | --- | --- |
| Micro | Une fonction, un test, une correction, un refactoring interne | Ce fichier seulement |
| Macro | Un jalon de la [feuille de route](roadmap.md) se termine, ou une décision durable change l'architecture, une API entre crates ou un format | Ce fichier, puis les documents généraux concernés (README, feuille de route, historique, design, ADR, décisions) |

Exception : une équation, une hypothèse physique ou une tolérance qui change est corrigée tout de suite dans sa fiche ou dans les [cas de référence](../validation/reference-cases.md), pour que le code ne soit jamais validé contre un document faux.

## Jalon en cours : V0.4 — corps rigides et référentiels

Critère de sortie : voir la [feuille de route](roadmap.md).

- [x] Orientation, vitesse angulaire, moments d'inertie, couples
- [x] Formes orientées et points de contact
- [x] Rotation libre : bilans vérifiés
- [x] Frottement de Coulomb (prévu en V0.5, avancé)
- [ ] Référentiels accélérés ou en rotation, forces fictives

**Prochaine étape :** les référentiels. Avant ou après : réduire le coût des tas denses. Objectif de démonstration : un mur frappé qui se brise (V0.5).

## Ce qui existe

| Élément | État constaté |
| --- | --- |
| Outils | Rust 1.100.0, fixé par `rust-toolchain.toml`, avec rustfmt et Clippy |
| Workspace | `crates/engine-core`, `crates/physics-dynamics` et `apps/simulation-cli`, dépendances `glam` 0.34.3 et `hecs` 0.11.2 |
| Moteur | Particule, gravité uniforme, ressort linéaire, traînées (quadratique et sphère), poussée d'Archimède, flottaison d'une sphère, masse ajoutée, trois intégrateurs à pas fixe (Euler semi-implicite par défaut), validation des entrées et des pas ; formes convexes, assemblages et plans ; chocs sans traversée en translation, appuis, rotation et frottement de Coulomb |
| CLI | Scénarios `free-motion`, `free-fall`, `projectile`, `oscillator`, `quadratic-drag`, `sphere-drag`, `water-sink`, `float`, `drop-race` (trois corps), `bounce` (rebond, Verlet), `stack` (empilement), `tumble` (pavé qui culbute, avec colonnes de rotation), export CSV. Conditions initiales fixées par scénario ; `--dt`, `--steps`, `--mass`, `--integrator` et `--out` réglables |
| Jalons terminés | V0.0 à V0.3 (V0.2 et V0.3 en local seulement) |

## Dernières vérifications

- 27 novembre 2026, local (Windows) : formatage, Clippy et 101 tests réussis (tests en `--release` ; la CI les lance sans optimisation, où la suite des contacts a déjà dépassé 5 minutes).
- Rebond, erreur maximale à `h = 1 ms` sur 2 s : Verlet `0.012 mm`, Euler semi-implicite `14.7 mm`.
- Intégration continue : dernière exécution vérifiée sur `[WIP] core` (`6b775a7`). Rien de plus récent n'a été vérifié. Le workflow se déclenche désormais sur toutes les branches, à compter du prochain push.
- Mesure du 27 novembre 2026 : `cargo run --release -p physics-dynamics --example throughput`, base `8881674` plus changements non commités, AMD Ryzen 7 5800H, 15 Go, 5 répétitions, médiane en ms par pas (champ de gravité, sphères espacées) :

| Corps | Sans contacts | Avec contacts (min – max) |
| ---: | ---: | --- |
| 10 | 0.009 | 0.053 (0.048 – 0.056) |
| 100 | 0.088 | 0.49 (0.46 – 0.66) |
| 1000 | 0.89 | 7.5 (7.2 – 8.0) |

Avec contacts, environ deux fois plus lent qu'avant la rotation.

- Tas en boîte (mesure unique, exploration non conservée, `h = 5 ms`, `μ = 0.5`) : 60 cubes `74 ms/pas` ; 60 sphères `121 ms` ; 40 formes mêlées `154 ms`. Avant la rotation : 2 à 20 ms. Aucune création d'énergie ni fuite.

## Notes en cours

- **Coût des tas denses** : le solveur itère jusqu'à 4000 fois, sur un seul cœur, sans mise en sommeil. Relâcher la tolérance casse les hautes piles (essayé). Pistes à mesurer : sous-pas, contraintes souples, mise en sommeil, plusieurs cœurs.
- Colonne élastique de corps qui tournent : gain d'énergie d'ordre `h` (voir la fiche des contacts).
- Pas de détection continue pour la rotation.
- Une forme absente n'est signalée qu'au premier pas, sans désigner le corps.
- Flottaison à amortir : probablement surtout par rayonnement de vagues (à confirmer). Piste : Hulme (1982) ; validation : Kramer et al. (2021).
- La masse conservée lors d'un retrait de corps est à la charge de l'appelant.
