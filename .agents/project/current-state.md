# État actuel

Document de travail au quotidien. Il est mis à jour à chaque étape **micro**. La documentation générale n'est touchée qu'à une étape **macro**.

| Niveau | Quand | Documents à mettre à jour |
| --- | --- | --- |
| Micro | Une fonction, un test, une correction, un refactoring interne | Ce fichier seulement |
| Macro | Un jalon de la [feuille de route](roadmap.md) se termine, ou une décision durable change l'architecture, une API entre crates ou un format | Ce fichier, puis les documents généraux concernés (README, feuille de route, historique, design, ADR, décisions) |

Exception : une équation, une hypothèse physique ou une tolérance qui change est corrigée tout de suite dans sa fiche ou dans les [cas de référence](../validation/reference-cases.md), pour que le code ne soit jamais validé contre un document faux.

## Jalon en cours : V0.5 — contacts et contraintes

Critère de sortie : voir la [feuille de route](roadmap.md). La V0.4 (corps rigides et référentiels) est terminée en local depuis le 28 novembre 2026.

- [x] Frottement de Coulomb ; plan incliné comparé à la référence
- [x] Liaisons qui cèdent ([ADR 0019](../design/adr/0019-structures.md))
- [ ] Pile de boîtes stable sur une durée fixée
- [ ] Articulations ; pendule comparé à une référence
- [ ] Démonstration du mur frappé qui se brise aux liaisons

**Prochaine étape :** essai à la main de la casse par l'auteur, puis le reste de la V0.5.

## Ce qui existe

| Élément | État constaté |
| --- | --- |
| Outils | Rust 1.100.0, fixé par `rust-toolchain.toml`, avec rustfmt et Clippy |
| Workspace | `crates/engine-core`, `crates/physics-dynamics`, `crates/physics-structures`, `apps/simulation-cli` et `apps/sandbox` ; `glam` 0.34.3, `hecs` 0.11.2, `rayon` 1.12 (calcul parallèle dans `engine-core`, qui reste sans rendu), et pour le bac à sable `wgpu` 30, `winit` 0.30 |
| Moteur | Particule, gravité uniforme, ressort linéaire, traînées (quadratique et sphère), poussée d'Archimède, flottaison d'une sphère, masse ajoutée, trois intégrateurs à pas fixe (Verlet vitesse par défaut), validation des entrées et des pas ; formes convexes, assemblages et plans ; chocs sans traversée en translation, appuis, rotation et frottement de Coulomb ; référentiel accéléré ou en rotation ; mise en sommeil des groupes immobiles ([fiche](../knowledge/physics/mechanics/sleeping.md)) |
| CLI | Scénarios `free-motion`, `free-fall`, `projectile`, `oscillator`, `quadratic-drag`, `sphere-drag`, `water-sink`, `float`, `drop-race` (trois corps), `bounce` (rebond, Verlet), `stack` (empilement), `tumble` (pavé qui culbute, avec colonnes de rotation), `carousel` (mouvement libre vu d'un repère tournant), export CSV. Conditions initiales fixées par scénario ; `--dt`, `--steps`, `--mass`, `--integrator` et `--out` réglables |
| Jalons terminés | V0.0 à V0.4 (V0.2 à V0.4 en local seulement) |

## Dernières vérifications

- 28 novembre 2026, local (Windows) : formatage, Clippy et 183 tests réussis, 3 mesures ignorées (`--release`). `carousel` à `t = 1 s` : `6e-5 m` de la valeur exacte.
- Sommeil, `breaking_cost` : après la casse, 37 pièces sur 37 endormies, `0.22 ms/pas` contre `2.12` sans sommeil. Pendant la casse, total `4.7-4.8 s` (sans sommeil `5.2 s`), pire pas inchangé (`~255 ms`). Image de l'état final contrôlée : aucun débris en l'air.
- Joueur physique : pousse `32 kg` de pin, ne déplace pas `499 kg` d'acier (tests). Ressenti en jeu **non essayé**.
- Coût de la casse, `cargo test --release -p sandbox breaking_cost -- --ignored --nocapture` (trois dalles qui se fendent, 480 pas, budget `8.3 ms`), AMD Ryzen 7 5800H (8 cœurs), base `a384841` plus changements non commités, avant et après dos à dos (3 répétitions alternées) : total `8.3-8.5 s` → `5.4-5.5 s`, pire pas `378-387 ms` → `267-276 ms`, médiane `4.4-5.2` → `3.6 ms`, pas hors budget `183-186` → `101-102`. Calculs fusionnés puis groupes parallèles : état final identique au bit près à chaque étape. Démarrage à chaud des groupes serrés : trajectoire différente (36 pièces → 37).
- `throughput` : compilé d'un seul bloc (`CARGO_PROFILE_RELEASE_CODEGEN_UNITS=1`), vol libre identique avant et après, 100 sphères en contact `0.47` → `0.36 ms`, 1000 `6.7` → `6.5 ms`. Avec le réglage par défaut, le vol libre mesure environ 25 % de plus qu'avant à 100 et 1000 corps, effet du découpage du code par le compilateur (dernière mesure : `0.095` et `0.90 ms`) ; avec contacts, `0.43 ms` à 100 corps et `7.9 ms` à 1000. Réglage de compilation inchangé.
- Essai du bac à sable par l'auteur : gravité, casse et réactions jugées correctes ; lag à la casse.
- Physique sur son fil : même état au bit près qu'en pas directs (test) ; fenêtre ouverte 600 images sur `chantier` et `mur`. La fluidité pendant une casse n'est **pas** encore essayée à la main.
- Casse d'une poutre contrôlée sur capture. L'auteur a essayé le jeu et signalé des objets figés en l'air (corrigé).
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

- **Prochain chantier : la déformation**, pour le jeu et le laboratoire (demande de l'auteur).
- **Casse précise et adaptative** (crans 4 et 5, [fiche](../knowledge/physics/mechanics/structures.md)) : cran 3 inchangé (empreinte `breaking_cost` `85b665897404fca6`). `fracture_cost` (poutre chargée, 480 pas) : crans 3, 4, 5 : `7`, `6`, `7` pièces, total `295`, `183`, `1778 ms` (au cran 5, surtout l'effort des contacts au maximum). Pas mesuré sur un gros effondrement, où plus de plans peuvent donner plus de morceaux.
- **Sauvegardes** (`sauvegardes/`, non versionné) : scénario = actions faites avant le premier pas, au laboratoire (texte) ; relecture binaire. Rechargé, un scénario redonne la même simulation au bit près (test, sans corps du joueur). Un fichier n'est jamais écrasé ; la liste propose les `12` plus récents ; pas de suppression ni de nom choisi.
- **Modes, précision et replay** ([ADR 0007](../design/adr/0007-reference-frames-and-simulation-modes.md)) : menu d'accueil, paramètres (`O` ou `Échap`), laboratoire en pause puis `P` pour calculer et `R` pour revoir. Replay perdu au rechargement s'il n'est pas sauvegardé ; `40` octets par pièce et par image, à 60 images par seconde simulée. Le fil de calcul rend la scène après `0.1 s`. `precision_cost` (tour de 7 cubes), crans 1 à 5 : `0.99`, `1.36`, `2.03`, `6.73`, `16.9 ms/pas` ; à tous les crans la tour tient. Écrans contrôlés sur captures ; clavier, souris et déroulement **non essayés à la main**.
- **Recouvrements dans les gros tas** (essais sur copie, rien d'intégré) : sur la tour (4 blocs, 3 lâchés), `~100 ms` sur `~180` par pas en fin d'effondrement, 20 tours faits à chaque pas pour un pire recouvrement qui passe de `24.09` à `23.94 mm`. Essayé et **écarté** : arrêt quand la somme stagne (`175` → `70 ms`, mais recouvrements jusqu'à `6 cm`) ; propagation de choc, seul le corps le plus loin du sol bougeant (Guendelman et al. 2003, connue par résumé). Sur 8 effondrements de 9 s : calcul total `540` → `556 s`, pièces `1892` → `2434` (plus dans 6 cas sur 8), énergie mécanique créée `103` → `653 kJ` (plus dans les 8 cas).
- **Bilan des optimisations** : scénario `breaking_cost` porté sur `a384841`, comparé à la version actuelle (3 essais alternés, jeu fermé) : total `6.08-6.13 s` → `0.43-0.48 s`, pire pas `292-301` → `20-22 ms`, pas hors budget `99-108` → `5` sur 480. La physique a aussi changé (36 pièces → 19) : ce n'est pas un gain d'optimisation seul. Sommeil des tas laissé en l'état (décision de l'auteur).
- **Orientation à la pose** : rotations autour de `x`, `y` et `z` par crans de 15° (Tab pour choisir, molette). Le refus d'un recouvrement compare les boîtes englobantes : une pièce penchée est refusée plus loin de ses voisines qu'elle ne le devrait.
- **Rollback du joueur** : en courant, la caméra devançait le corps (`8 m/s²` au plus) de plus d'`1 m` et était ramenée d'un coup (`0.79 m` reproduit). Désormais elle l'attend, sans revenir en arrière (test). Quand un pas dépasse `50 ms`, un seul est lancé à la fois.
- **Lag signalé par l'auteur** (28 novembre 2026) : tour de blocs de béton de 8 m³ puis blocs lâchés du sommet, `836` corps dont `12` endormis. **Non résolu.** Reproduit sans affichage (copie instrumentée, 4 blocs empilés, 3 lâchés, 20 s simulées).
- **Casse au repos corrigée** ([fiche](../knowledge/physics/mechanics/structures.md)) : sur les 16 dernières cassures enregistrées, 9 venaient d'efforts disparus retenus par le lissage, 7 de gravats réellement pincés à `10-20 kN`. Avant : encore `403` → `430` pièces entre 13 et 20 s. Après : `485` pièces de 11 à 20 s, aucune nouvelle (la trajectoire diffère, d'où un total plus élevé), `~100-180 ms/pas`. `breaking_cost` : empreinte `ccba520a27a9a729` → `85b665897404fca6`, 19 pièces, total `790 ms`, pire pas `41 ms`.
- **Sommeil des tas, à faire** : après correction, presque plus rien ne bouge (médiane nulle, 1 à 3 pièces au-dessus du seuil) mais `399` pièces restent éveillées. Un groupe de `196` sans aucune pièce rapide a toutes ses immobilités remises à zéro, vraisemblablement par le critère d'équilibre (1 à 2 pièces refusées ; décompte approché, sans les voisins endormis).
- **Revue du code** : pas de fuite mesurée (30 cycles construire, casser, retirer : `241` → `301 Ko` vivants ; 8 scènes détruites : retour à `118 Ko`) ; seules les tables des identifiants de corps grandissent, jamais réutilisés (quelques dizaines d'octets par corps créé). `800` pièces endormies : pas au repos `3.6` → `1.6 ms`, image de la scène `1.76` → `0.46 ms` (`811` → `10` allocations). `lto = "fat"` et `codegen-units = 1` : `breaking_cost` `~1.11` → `1.00 s`, empreinte inchangée ; `throughput` (1 essai de 5 répétitions), vol libre à 1000 corps `0.90` → `0.50 ms`, avec contacts `7.9` → `6.35 ms`. Compilation du bac à sable plus longue (`3 min 17 s` après modification).
- **Parallélisation** (8 cœurs, 16 threads, machine au repos, 2 répétitions) : 240 premiers pas des 20 dalles `38.3-39.0 s` à 1 thread, `33.2-34.7` à 4, `29.9-30.0` à 8, `30.3` à 16 (1 essai). Correction des recouvrements `11.7` → `6.4 s`, appuis `5.2` → `4.0`, chocs `2.2` → `1.5` ; groupes serrés inchangés (`~18 s`, un seul groupe). Résultats identiques au bit près. Avec le jeu ouvert en même temps, 16 threads étaient plus lents qu'un seul.
- **Casse avec énergie de fissure** ([fiche](../knowledge/physics/mechanics/structures.md)) : `breaking_cost` passe de 37 à 22 pièces, total `~5.0 s` → `~1.9 s`, pire pas `~270` → `~65 ms`. Les mesures de casse ci-dessus datent d'avant.
- **Blocages** ([fiche](../knowledge/physics/mechanics/contacts.md)) : résolution des seuls contacts utiles. `breaking_cost` : total `~1.9 s` → `1.06 s`, pire pas `~65` → `38 ms`, pas hors budget `~44` → `22`.
- **Gros effondrements toujours injouables** : 20 dalles de béton de 2 × 2 × 0,1 m lâchées ensemble : à la 2ᵉ seconde `~1280` → `253 ms/pas`, puis `~1 s/pas` vers 460 pièces (environ 5500 contacts d'appui). Postes restants : écarter les recouvrements (40 %), blocages (28 %), appuis (25 %). Pistes : répartition de masse pour calculer sur plusieurs cœurs ou la carte graphique (Tonge et al. 2012), correction des recouvrements parallèle, même méthode de contacts utiles pour les appuis (à valider).
- **Sommeil** : les sphères (boules lancées) ne dorment jamais ; un tas où un seul corps s'agite reste entièrement éveillé.
- **Pics à la casse** : réduits, pas supprimés. Le premier poste reste `unjam` (blocs lourds appuyant sur des morceaux contre le sol), jusqu'à 4000 itérations même en contacts interactifs. La parallélisation n'aide que s'il y a **plusieurs** groupes indépendants. Le limiter à 150 itérations reste un compromis de précision non appliqué (à décider par l'auteur). Pistes à mesurer : arrêt par groupe (gain estimé 25 % du travail des contraintes, mais résultats différents), comprendre pourquoi ces groupes ne convergent pas, écarts entre pièces calculés sur plusieurs cœurs.
- Démarrage à chaud des groupes serrés : sur 23 résolutions mesurées, résidu supérieur à `1e-3` : 16 → 11, médiane `6.9e-3` → `8.5e-4`, maximum inchangé `1.8e-2`, aucune hausse d'énergie cinétique. Pas de test dédié.
- Structures ([ADR 0019](../design/adr/0019-structures.md)) : 65 matériaux sur 92 ont une résistance estimée ; les fixations par clous et au sol aussi. Les pièces se fendent par des coupes planes ; pas de plasticité. Coût des efforts : `8 ms/pas` pour 80 pièces liées.
- À venir, demandés : éditeur de formes (dessin puis extrusion, puis 3D), creusement.
- Bac à sable : `cargo run --release -p sandbox` (scène `chantier` par défaut, construction à la souris). La pose refuse un recouvrement d'après des boîtes englobantes, donc parfois à tort près d'un objet incliné. Au moins un objet reste toujours. Le joueur a un corps (capsule de `75 kg`, qui ne tourne pas, poussée au plus `600 N`, vitesse au plus `6 m/s` ; choix de jeu) : `V` bascule en caméra libre, `Ctrl` court. Aucune limite au nombre d'objets depuis le 28 novembre 2026 (demande de l'auteur) : avant, la casse pouvait atteindre 160 pièces et bloquer la construction, limitée à 80. À 160 corps, l'auteur voyait `8.5 ms/pas` ; au-delà, la simulation ralentit.
- Mesures du bac à sable antérieures à Verlet par défaut et au bilan d'énergie : Coût mesuré par pas avec contacts interactifs (150 itérations) : mur `2.5 ms`, tour de 7 cubes `3 ms` (`16 mm` de glissement en 10 s) ; pics isolés au-delà de `100 ms` dans la scène des formes. Avec les contacts précis, la tour immobile coûtait `30 ms`.
- **Coût des tas denses** (mesuré avant la parallélisation) : le solveur itère jusqu'à 4000 fois, sans mise en sommeil ; un tas forme un seul groupe, donc un seul cœur. Relâcher la tolérance casse les hautes piles (essayé). Pistes à mesurer : sous-pas, contraintes souples, mise en sommeil, plusieurs cœurs.
- Pas de détection continue pour la rotation.
- Une forme absente n'est signalée qu'au premier pas, sans désigner le corps.
- Flottaison à amortir : probablement surtout par rayonnement de vagues (à confirmer). Piste : Hulme (1982) ; validation : Kramer et al. (2021).
- La masse conservée lors d'un retrait de corps est à la charge de l'appelant.
