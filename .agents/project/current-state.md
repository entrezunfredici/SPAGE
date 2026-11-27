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
| Workspace | `crates/engine-core`, `crates/physics-dynamics`, `apps/simulation-cli` et `apps/sandbox` ; `glam` 0.34.3, `hecs` 0.11.2, et pour le bac à sable `wgpu` 30, `winit` 0.30 |
| Moteur | Particule, gravité uniforme, ressort linéaire, traînées (quadratique et sphère), poussée d'Archimède, flottaison d'une sphère, masse ajoutée, trois intégrateurs à pas fixe (Verlet vitesse par défaut), validation des entrées et des pas ; formes convexes, assemblages et plans ; chocs sans traversée en translation, appuis, rotation et frottement de Coulomb |
| CLI | Scénarios `free-motion`, `free-fall`, `projectile`, `oscillator`, `quadratic-drag`, `sphere-drag`, `water-sink`, `float`, `drop-race` (trois corps), `bounce` (rebond, Verlet), `stack` (empilement), `tumble` (pavé qui culbute, avec colonnes de rotation), export CSV. Conditions initiales fixées par scénario ; `--dt`, `--steps`, `--mass`, `--integrator` et `--out` réglables |
| Jalons terminés | V0.0 à V0.3 (V0.2 et V0.3 en local seulement) |

## Dernières vérifications

- 28 novembre 2026, local (Windows) : formatage, Clippy et 140 tests réussis (`--release`). Fenêtre ouverte sans erreur ; casse d'une poutre contrôlée sur capture. L'auteur a essayé le jeu et signalé des objets figés en l'air (corrigé).
- Contacts : le bilan d'énergie ne porte plus que sur les rebonds ; colonne élastique, gain au pic `0.36 %` à `1 ms`.
- Rebond, erreur maximale à `h = 1 ms` sur 2 s : Verlet `0.012 mm`, Euler semi-implicite `14.7 mm`.
- Intégration continue : réussie sur `0f5ad93` (`v0.3-ecs`, Ubuntu et Windows). Le bac à sable, ajouté ensuite, n'y est pas encore passé ; sa compilation sous Linux n'est pas vérifiée.
- Mesure du 27 novembre 2026, avec Verlet par défaut et le bilan d'énergie : `cargo run --release -p physics-dynamics --example throughput`, base `8881674` plus changements non commités, AMD Ryzen 7 5800H, 15 Go, 5 répétitions, médiane en ms par pas (champ de gravité, sphères espacées) :

| Corps | Sans contacts | Avec contacts (min – max) |
| ---: | ---: | --- |
| 10 | 0.009 | 0.048 (0.047 – 0.051) |
| 100 | 0.082 | 0.55 (0.46 – 0.63) |
| 1000 | 0.78 | 7.1 (6.6 – 7.1) |

Avec contacts, environ deux fois plus lent qu'avant la rotation.

- Tas en boîte (mesure unique, exploration non conservée, `h = 5 ms`, `μ = 0.5`) : 60 cubes `74 ms/pas` ; 60 sphères `121 ms` ; 40 formes mêlées `154 ms`. Avant la rotation : 2 à 20 ms. Aucune création d'énergie ni fuite.

## Notes en cours

- Structures ([ADR 0019](../design/adr/0019-structures.md)) : 65 matériaux sur 92 ont une résistance estimée ; les fixations par clous et au sol aussi. Les pièces se fendent par des coupes planes ; pas de plasticité. Coût des efforts : `8 ms/pas` pour 80 pièces liées.
- À venir, demandés : éditeur de formes (dessin puis extrusion, puis 3D), creusement.
- Bac à sable : `cargo run --release -p sandbox` (scène `chantier` par défaut, construction à la souris). La pose refuse un recouvrement d'après des boîtes englobantes, donc parfois à tort près d'un objet incliné. Au moins un objet reste toujours.
- Mesures du bac à sable antérieures à Verlet par défaut et au bilan d'énergie : Coût mesuré par pas avec contacts interactifs (150 itérations) : mur `2.5 ms`, tour de 7 cubes `3 ms` (`16 mm` de glissement en 10 s) ; pics isolés au-delà de `100 ms` dans la scène des formes. Avec les contacts précis, la tour immobile coûtait `30 ms`.
- **Coût des tas denses** : le solveur itère jusqu'à 4000 fois, sur un seul cœur, sans mise en sommeil. Relâcher la tolérance casse les hautes piles (essayé). Pistes à mesurer : sous-pas, contraintes souples, mise en sommeil, plusieurs cœurs.
- Pas de détection continue pour la rotation.
- Une forme absente n'est signalée qu'au premier pas, sans désigner le corps.
- Flottaison à amortir : probablement surtout par rayonnement de vagues (à confirmer). Piste : Hulme (1982) ; validation : Kramer et al. (2021).
- La masse conservée lors d'un retrait de corps est à la charge de l'appelant.
