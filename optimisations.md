# SPAGE — Audit des performances du jeu

29 décembre 2026 · Windows · Ryzen 7 5800H, 16 processeurs logiques · Rust 1.100.0

L’audit couvre le jeu, ses échanges avec le moteur, le rendu et les tests de charge. Les propositions ci-dessous restent à mesurer avant intégration.

## Priorités

| Ordre | Problème observé | Première action |
|---|---|---|
| 1 | Le mur de 100 briques sans choc descend à **47–49 %** du temps réel sur la dernière version testée. | Mesurer le sommeil du mur et le coût de recalcul des efforts avant de modifier le solveur. |
| 2 | Eau et Lave ralentissent malgré un affichage fluide. Le décor de 3 000 cubes atteint désormais 91–97 %, avec peu de marge. | Chronométrer les parcours des pièces au repos et les délais entre calcul, construction de la vue et lot suivant. |
| 3 | Sur Formes, la lumière directe ramène l’affichage à **28–31 images/s**, avec une physique à 99–100 %. | Mesurer séparément le calcul d’éclairage et l’attente du GPU. Supprimer la copie redondante des objets dans le rendu ordinaire. |
| 4 | L’aide cache la scène sur les petites captures. Les durées invalides produisent des WAV vides. | Rendre l’aide compacte et rejeter les valeurs invalides à l’entrée. Ces deux changements peuvent être testés indépendamment. |

## Versions et contrôles

- **Copie de travail initiale** sur `7df74d1` avec modifications locales. Formatage et Clippy réussis. Sur le workspace, **927 tests réussis, 0 échec, 75 ignorés**, dont 206 réussis et 29 ignorés dans le jeu. Les tests de la CLI sont inclus. Les captures, les exports et le binaire de charge ont également été compilés depuis cette copie.
- **Changement en cours d’audit.** Les sources de `scene.rs`, `scene/chamber.rs` et `contact/separation.rs` ont changé après la compilation des tests. La révision `4c18696` contient ces changements. Les chiffres précédents ne certifient donc pas cette révision. Les liens de code visent la version actualisée.
- **Traçabilité.** Les préfixes SHA-256 des exécutables locaux sont `69B83A6F5A248A7B` pour les exports et `593F27905B5BB9A3` pour la charge. Ils identifient les binaires utilisés. La révision initiale seule ne permet pas de reconstruire les modifications non validées à l’époque.

## Partie jouée en fenêtre

Lancement avec `cargo run --release -p sandbox` après la mise à jour des sources, sur `4c18696` (binaire `4B3D39CB7E89F80F…`). Mode Jeu, Optimix, précision 3/5. Sur Chantier, `H` a masqué l’aide. Sur Mur (`1`), la boule lancée avec `F` a déplacé les blocs centraux. Le compteur est passé de 12 corps endormis à 13 corps éveillés, puis 12 se sont rendormis. La pause et la reprise avec `P` ont fonctionné. Fermeture normale, code 0.

Les relevés ci-dessous proviennent du titre de la fenêtre, environ toutes les 620 ms, sans déplacement de la caméra. Chaque ligne donne le minimum et le maximum observés. Ces séries courtes décrivent une session et n’isolent pas le coût GPU.

| Scène ou manipulation | Relevés | Images/s | Physique en ms/pas | Vitesse simulée |
|---|---:|---:|---:|---:|
| Eau (`6`), 4 corps | 6 | 67–79 | 5,3–7,7 | 76–97 % |
| Lave (`7`), 4 corps | 6 | 60–73 | 6,8–9,2 | 65–92 % |
| Formes (`3`), 12 corps | 4 | 83–90 | 0,5–0,6 | 99–100 % |
| Formes, lumière en direct (`L`) | 4 | 28–31 | 0,4–0,5 | 99–100 % |
| Formes, retour au rendu ordinaire (`L`) | 4 | 77–85 | 0,6–0,7 | 97–100 % |

**Deux ralentissements distincts.** Sur Formes, le calcul physique suit encore le temps réel avec la lumière directe. L’interface indiquait déjà une taille de rendu de 35 % sur une capture. Sur Eau et Lave, l’affichage reste à 60 images/s ou plus alors que le temps simulé prend du retard. Il faut suivre les deux indicateurs. Le titre rapporte le coût moyen des pas livrés par le [fil de physique](apps/sandbox/src/physics.rs#L51), sans compter le délai de reprise par le fil principal. Sur ces deux scènes, mesurer séparément le calcul du fluide, la production de [la surface](apps/sandbox/src/scene/water.rs#L597), la construction de [la vue](apps/sandbox/src/scene.rs#L2592) et le temps entre deux lots. La cause exacte du retard reste à isoler.

## Essais fonctionnels en release

| Essai | Résultat observé |
|---|---|
| 27 scènes de [main.rs](apps/sandbox/src/main.rs#L125), chacune pendant 0,5 s simulée (60 pas) | 27 sorties de code 0, 27 PNG décodables de 960 × 540 et d’empreintes distinctes. Inspection visuelle par sondage sur `mur`, `eau` et `roue`. |
| `mur` pendant 1 s, puis `formes` pendant 2 s, avec son et capture | Respectivement 0 et 234 bruits signalés. Pour `formes`, en-tête WAV stéréo 48 kHz, 16 bits, 384 000 octets de données, soit 2 s. Pas d’évaluation auditive. |
| Photo de `circuit` après 1 s | 33 corps, 2 passes, 1,69 s annoncée sur AMD Radeon(TM) Graphics. Circuit visible et image encore bruitée. Essai unique pendant d’autres travaux, sans valeur de référence pour le débit du jeu. |
| `chantier --seconds NaN` et `chantier --seconds -1`, avec `--son` | **Anomalie reproduite** sur les deux entrées. Code 0 et fichier de 44 octets, réduit à l’en-tête WAV. [L’analyse des arguments](apps/sandbox/src/main.rs#L269) accepte tout flottant que Rust sait lire. Exiger une durée finie et positive ou nulle, retourner le code 2 et tester l’absence de fichier en cas d’erreur. |

Ce contrôle court vérifie le démarrage, l’avancement et l’export des scènes. Il ne valide ni leur stabilité à long terme ni l’exactitude de toutes les lois physiques.

## Charge physique mesurée

### Nouvelle mesure sur 4c18696 avec modification locale de objects.rs

Le 29 décembre, nouvelle compilation par `cargo test --release -p sandbox game_load --locked -- --ignored --nocapture`, puis deuxième exécution du même binaire avec `scene::load::game_load --exact --ignored --nocapture`. Préfixe SHA-256 du binaire `F3540086F6C7F355`, objet Git de [objects.rs](apps/sandbox/src/objects.rs) `581c4f8b`. Même protocole et mêmes unités que le relevé initial ci-dessous. Seul le test de charge a été relancé.

**Six scénarios sur neuf atteignent l’objectif aux deux passages.** Les trois murs maçonnés restent sous 90 %. Le décor atteint 97 % puis 91 %. Les deux exécutions durent 36,26 s et 36,10 s.

| Scène | Pièces | Médiane (ms) | p95 (ms) | Pire pas (ms) | Vitesse minimale |
|---|---:|---:|---:|---:|---:|
| `macon-100-repos` | 101 | 13,21 / 12,65 | 24,3 / 25,4 | 28 / 28 | **49 / 47 %** |
| `macon-60-choc` | 64 | 11,31 / 12,07 | 15,6 / 16,0 | 18 / 18 | **62 / 57 %** |
| `macon-60-repos` | 61 | 7,63 / 7,98 | 13,3 / 14,0 | 14 / 16 | **81 / 76 %** |
| `decor-3000` | 3 002 | 7,38 / 7,85 | 13,2 / 13,6 | 15 / 14 | 97 / 91 % |
| `murs-beton-verre` | 109 | 3,10 / 2,98 | 6,9 / 7,0 | 36 / 36 | 100 / 100 % |
| `mur-libre-48` | 52 | 2,48 / 2,47 | 3,4 / 3,4 | 4 / 4 | 100 / 100 % |
| `eboulis-50` | 51 | 1,98 / 1,87 | 2,4 / 2,3 | 3 / 3 | 100 / 100 % |
| `eboulis-100` | 101 | 3,55 / 3,36 | 4,9 / 4,5 | 9 / 8 | 100 / 100 % |
| `bloc-brise` | 7 | 0,07 / 0,07 | 0,2 / 0,2 | 4 / 4 | 100 / 100 % |

Les contrôles physiques passent, avec un recouvrement maximal échantillonné de 0,50 mm. Les neuf empreintes sont identiques entre ces deux exécutions. Par rapport à la première version, trois changent suivant les scènes. Il s’agit de `macon-60-choc` (`372e768489b1e3b4`), `bloc-brise` (`d66314e93c199ddb`, 7 pièces au lieu de 6) et `murs-beton-verre` (`668f64a2e511b4a2`, 109 pièces au lieu de 108). Il faudra comparer les trajectoires et les ruptures pour expliquer ces différences. Les versions n’ont pas été alternées, ce qui empêche d’attribuer les écarts de temps au seul changement de code.

### Relevé initial avant 4c18696

**Quatre scénarios sur neuf manquent l’objectif lors des deux passages**, même sans rendu. Le pas fixe de 1/120 s laisse 8,33 ms à l’ensemble de la simulation. Le [critère du projet](.agents/rules/performance.md) est de simuler 250 ms en au plus 277,8 ms de temps réel, soit au moins 90 % sur les 30 pas consécutifs les plus lents.

Deux passages successifs de [game_load](apps/sandbox/src/scene/load.rs#L38) en release, cran 3/5, éco désactivé, fenêtre fermée et compilations terminées. Chacun chronomètre 8 040 pas après préparation. Pour les chocs, les cinq départs sont décalés de −8, −4, 0, +4 et +8 mm. Les temps portent sur `Scene::step`, hors affichage, calcul des indicateurs et export. La colonne « pièces » indique le maximum des effectifs finaux, accessoire ou projectiles compris.

| Scène | Pièces | Départs × pas | Médiane (ms) | p95 (ms) | Pire pas (ms) | Vitesse minimale |
|---|---:|---:|---:|---:|---:|---:|
| `macon-100-repos` | 101 | 1 × 60 | 15,19 / 15,01 | 27,5 / 27,8 | 30 / 30 | **42 / 40 %** |
| `macon-60-choc` | 64 | 5 × 120 | 14,56 / 14,16 | 19,6 / 18,9 | 26 / 24 | **47 / 48 %** |
| `macon-60-repos` | 61 | 1 × 60 | 9,00 / 9,59 | 14,0 / 16,0 | 15 / 17 | **71 / 65 %** |
| `decor-3000` | 3 002 | 1 × 120 | 9,83 / 10,07 | 16,9 / 16,6 | 19 / 21 | **68 / 68 %** |
| `murs-beton-verre` | 108 | 5 × 240 | 3,73 / 3,49 | 8,8 / 8,0 | 59 / 63 | 92 / 100 % |
| `mur-libre-48` | 52 | 5 × 240 | 4,11 / 3,15 | 6,7 / 4,8 | 13 / 13 | 100 / 100 % |
| `eboulis-50` | 51 | 5 × 360 | 2,74 / 2,50 | 3,8 / 3,4 | 25 / 11 | 100 / 100 % |
| `eboulis-100` | 101 | 5 × 240 | 4,50 / 4,42 | 6,3 / 6,2 | 14 / 18 | 100 / 100 % |
| `bloc-brise` | 6 | 5 × 360 | 0,06 / 0,06 | 0,3 / 0,2 | 5 / 4 | 100 / 100 % |

Chaque paire donne le premier puis le second passage. Le p95 est le temps sous lequel se situent environ 95 % des pas, tous départs confondus. La vitesse retient le pire départ et plafonne à 100 %. Sur `murs-beton-verre`, un pas à 63 ms peut donc coexister avec l’objectif atteint sur 30 pas.

Les [contrôles physiques](apps/sandbox/src/scene/load.rs#L294) passent. Recouvrement maximal échantillonné de 0,40 mm pour 1 mm toléré, hausse maximale d’énergie mécanique sur un pas de 1,2 × 10⁻⁸ J, sous le seuil propre à chaque départ (10⁻⁶ fois le pic d’énergie cinétique, avec un plancher de 1 J pour ce pic). Les neuf empreintes de positions et orientations finales concordent entre les deux passages et avec le passage exploratoire. Les durées de ce dernier sont écartées car une compilation et des tests étaient en cours.

## Physique et temps de réponse

### Comprendre le coût des murs maçonnés

Comparer `macon-60-repos` à `macon-60-choc` pour isoler le surcoût des chocs, puis à `macon-100-repos` pour étudier la taille du mur. Les cas « repos » commencent après seulement [10 pas de préparation](apps/sandbox/src/scene/load.rs#L116). Ils ne garantissent pas que le mur soit déjà endormi. Prolonger la mesure à 5 s et séparer le temps avant et après endormissement.

Le moteur [saute les assemblages endormis](crates/physics-structures/src/world.rs#L1636) et [garde déjà deux factorisations](crates/physics-structures/src/analysis.rs#L228) par assemblage. La clé compare bit à bit les centres et les axes [dans le repère du monde](crates/physics-structures/src/world.rs#L1748). Un petit mouvement peut invalider ce calcul même si les liaisons internes restent inchangées. Pour 100 pièces liées dans un même ensemble, la matrice dense a 600 lignes et 600 colonnes, soit 2,88 Mo de coefficients en double précision.

**Essai prioritaire.** Relever les réussites et échecs du cache, le temps d’assemblage, de factorisation et de résolution, ainsi que le nombre d’appuis retirés. Si les échecs dominent, tester une formulation dans le repère rigide local avec transformation cohérente des forces, moments et axes. Invalider lors d’une rupture ou d’un changement des liaisons actives. Éviter d’arrondir simplement les clés. Comparer les efforts et l’instant de rupture sur les murs translatés et tournés, ainsi que le test [a_kept_factorization_gives_the_same_bits](crates/physics-structures/src/analysis.rs#L548). Le gain et la part du coût imputable aux matrices restent à établir.

### Décomposer les pas les plus longs

Le [choix du solveur](apps/sandbox/src/scene.rs#L2452) dépend de la précision, des débris et, dans la version actualisée, des cavités fermées. Dans [resolve_contacts](crates/engine-core/src/simulation.rs#L1280), un essai rapide copie les états proposés. Le [rapport des masses](crates/engine-core/src/contact/fast.rs#L222), puis le [bilan d’énergie ou le recouvrement](crates/engine-core/src/simulation.rs#L1724) peuvent faire rejouer le pas par le chemin ordinaire. Le code confirme cette possibilité. Sa fréquence pendant les pics reste inconnue.

Sur les cinq départs de la scène la plus lente, journaliser en mémoire le nombre de contacts, la taille du plus grand groupe, les tentatives rapides, le motif des refus et les durées des phases de détection, résolution, séparation et rupture. Exporter après la mesure. Si les refus dominent, chercher à rejeter plus tôt les cas déjà incompatibles ou à mutualiser une préparation identique entre les deux chemins. Sinon, optimiser la phase effectivement dominante. Préserver les contrôles d’énergie et de pénétration.

### Mesurer le coût des pièces au repos

[Scene::step](apps/sandbox/src/scene.rs#L2159) appelle [motions](apps/sandbox/src/scene/noise.rs#L28) qui reconstruit une table par corps à partir de toutes les pièces. Plusieurs pièces soudées peuvent désigner le même corps. [falls](apps/sandbox/src/scene.rs#L2557) reparcourt les pièces, puis un autre parcours recherche les pièces trop éloignées. Même sans source, [attract](apps/sandbox/src/scene/magnetism.rs#L488) cherche les aimants et [conduct](apps/sandbox/src/scene/circuit.rs#L1494) peut parcourir tous les matériaux pour rechercher une batterie.

Chronométrer ces opérations sur le décor de 3 000 cubes avant et après le premier contact. Si elles pèsent sur le budget, relever les mouvements une fois par corps et maintenir les indicateurs de présence des sources lors des changements de scène, ajouts, retraits et fractures. Contrôler le réveil, les bruits d’impact, la première chute et les courants induits sans batterie. Conserver la mémoire du fer et le nettoyage du dernier champ actif.

### Mesurer la latence des commandes séparément des images par seconde

Le [fil de physique](apps/sandbox/src/physics.rs#L51) rend la scène après un lot dont la limite de 100 ms est vérifiée **après** chaque pas. [App::advance](apps/sandbox/src/app.rs#L908) attend son retour avant d’appliquer les actions. Une caméra fluide peut donc coexister avec un lancer tardif. Un pas isolé peut dépasser la limite entière.

Enregistrer le délai entre la touche `F`, l’application de l’action et sa première image visible, au repos puis pendant un choc. Si l’attente entre plusieurs pas domine, tester un retour anticipé quand une commande arrive, en préservant l’ordre des actions et le pas fixe. Si un seul pas domine, raccourcir les lots ne suffira pas.

## Rendu et réactivité

### Dégager le viseur et éviter de reconstruire l’aide

**Observation visuelle.** Dans les captures `mur` et `eau`, les commandes recouvrent le centre de la scène. Dans `roue`, les indicateurs supplémentaires repoussent les dernières commandes hors de l’image, y compris le raccourci pour masquer l’aide. La [capture](apps/sandbox/src/main.rs#L310) force l’aide et la [configuration par défaut](apps/sandbox/src/settings.rs#L189) l’active aussi en jeu.

**Coût calculé.** Les [14 lignes fixes](apps/sandbox/src/hud.rs#L252) génèrent 6 104 rectangles, en comptant un fond par ligne et une suite de pixels allumés par segment horizontal de chaque glyphe. À [80 octets par instance](apps/sandbox/src/render.rs#L47), cela représente 488 320 octets préparés par image, soit 29,3 Mo/s à 60 images/s si les lignes sont toutes envoyées. Le rendu [limite l’ensemble à 12 000 rectangles](apps/sandbox/src/render.rs#L612), avec le viseur ajouté en dernier. Ces volumes sont déduits du code, sans mesure du temps GPU.

**Premier changement à essayer.** Afficher les actions utiles à l’outil courant et `H : aide`, garder la liste complète sur demande, réserver l’espace du viseur et permettre une capture sans aide. Réutiliser la géométrie des lignes constantes si le profil CPU le justifie. Vérifier la lisibilité et le viseur en 960 × 540 et 1280 × 720, avec et sans aide.

### Éviter les copies et les parcours répétés à chaque image

Dans [app.rs](apps/sandbox/src/app.rs#L1707), le jeu collecte les objets à dessiner. Dans [Graphics::draw](apps/sandbox/src/app.rs#L250), `partition` recopie tous les objets dans `solid` lorsque la lumière en direct est désactivée. Cette branche ignore ensuite `solid` et recopie les mêmes objets dans `shown`. Pour 3 000 objets, cela représente 3 000 copies de `Drawn` inutiles par image dès cette étape.

1. Réserver la partition au mode éclairage direct. Dans le chemin ordinaire, transférer le vecteur déjà constitué pour lui ajouter les repères, ou emprunter sa tranche quand il n’y a aucun repère.
2. Dans [render.rs](apps/sandbox/src/render.rs#L522), le rendu filtre la liste entière pour chacune des [16 formes standard](apps/sandbox/src/build.rs#L32). Cela donne 48 000 examens pour 3 000 objets, hors ombres, fragments et transparence. Tester un classement en un passage avec des listes réutilisables, en conservant l’ordre des instances dans chaque groupe.
3. En mode photo, court-circuiter la préparation des instances 3D une fois le cliché lancé. La [passe finale](apps/sandbox/src/render.rs#L649) n’affiche alors que le fond photographique et l’interface.

**Validation proposée.** Comparer les allocations et les temps CPU de préparation médians et au 95ᵉ percentile sur une petite scène puis sur un grand décor affiché. Vérifier visuellement les ombres, les transparences triées, les fantômes de pose et les repères. Le test physique `decor-3000` seul ne mesure aucun de ces coûts.

### Laisser le menu immobile au repos

[App::update](apps/sandbox/src/app.rs#L975) suspend le temps simulé dans le menu. La [boucle](apps/sandbox/src/app.rs#L1784) demande pourtant systématiquement l’image suivante et fonctionne en `ControlFlow::Poll`. Une scène statique continue donc à solliciter le rendu.

Tester un redessin sur événement pour un menu stabilisé, avec réveil à la fin d’un calcul, lors d’un survol, d’un changement de réglage, d’une restauration ou d’un redimensionnement. Conserver un rafraîchissement pendant les calculs progressifs et pour le test `--frames`. Mesurer le CPU et le GPU pendant 30 s sans entrée puis la latence de la première action.

### Distinguer l’attente de la carte et la durée du dessin

[Live::send](apps/sandbox/src/live.rs#L435) attend la fin du calcul GPU à chaque envoi. Le [rendu ordinaire](apps/sandbox/src/app.rs#L288) attend sur les images choisies par [Pace::due](apps/sandbox/src/pace.rs#L101), jusqu’à chaque image si la dernière mesure dépasse 8 ms. Le chronomètre part avant la soumission et peut inclure du travail déjà en file. Cette attente sert au réglage automatique de résolution.

Tracer d’abord acquisition, préparation CPU, soumission, attente et taille réellement rendue. Si l’attente explique les saccades, essayer des horodatages GPU avec lecture différée sur les cartes compatibles. Garder une mesure de secours et vérifier que la résolution ne se met pas à osciller. Comparer à résolution identique avant de juger la fluidité du réglage adaptatif.

## Fiabilité des mesures

| Point vérifiable dans le code | Conséquence | Correction proposée |
|---|---|---|
| [circuit_cost](apps/sandbox/src/scene/circuit.rs#L2325) appelle `electrify` puis [Scene::step](apps/sandbox/src/scene.rs#L2159), qui appelle aussi `electrify`. [magnet_cost](apps/sandbox/src/scene/magnetism.rs#L2018) fait de même avec `attract` et `electrify`. | Les états peuvent évoluer deux fois. Le premier chronomètre le tout, le second mesure uniquement les appels supplémentaires. Les résultats ne représentent pas un pas normal. | Instrumenter les appels à leur emplacement réel sous configuration de test. Vérifier sur 240 pas que les positions, courants et charges finales restent identiques avec et sans chronométrage. |
| [Graphics::draw](apps/sandbox/src/app.rs#L228) peut sortir sans présenter l’image. [Le compteur](apps/sandbox/src/app.rs#L1786) avance quand même. Le titre compte quant à lui des mises à jour et [sa minuterie](apps/sandbox/src/app.rs#L1052) inclut le temps passé au menu. | `--frames` peut surestimer les présentations. La première valeur après une longue pause au menu peut être trop faible. | Compter les appels à `present` aboutis, signaler séparément les acquisitions manquées et réinitialiser la fenêtre de mesure en quittant le menu. Tester une réduction et une restauration de fenêtre. |
| [game_load](apps/sandbox/src/scene/load.rs#L294) vérifie le recouvrement tous les dix pas et affiche les échecs de vitesse sans faire échouer le test. | Un pic transitoire peut passer inaperçu et un test vert peut masquer un jeu ralenti. | Garder le suivi de performance séparé des assertions physiques. Rejouer les cas critiques avec contrôle à chaque pas hors chronométrage. |

## Mémoire et robustesse

- **Relectures du laboratoire.** [Scene::picture](apps/sandbox/src/scene.rs#L2413) stocke la pose de chaque pièce, même fixe, [60 fois par seconde simulée](apps/sandbox/src/replay.rs#L19). Pour 1 000 pièces pendant 10 minutes, cela représente 36 millions de poses, soit au moins 1,296 Go pour les seuls champs (identifiant de 8 octets et 7 flottants de 4 octets). C’est une estimation hors alignement, image initiale et maillages. Tester des images clés avec stockage des seules poses modifiées entre elles. Vérifier les sauts arrière, les fractures, la lecture des anciens fichiers et l’identité des poses reconstruites.

- **Dessins sur mesure.** [Outline::made](apps/sandbox/src/outline.rs#L437) déduplique les plans par recherche linéaire et conserve chaque plan distinct avec `Box::leak` dans une table statique. C’est un choix explicite pour conserver `Copy`. La mémoire reste retenue jusqu’à la fermeture du processus, y compris si le joueur change de scène. Mesurer les octets retenus et le temps de validation après 1 000 plans distincts, puis après réouverture des mêmes plans. Si nécessaire, remplacer les références permanentes par des identifiants liés à un registre dont la durée de vie couvre aussi l’inventaire et les relectures.
- **Exports audio.** [record et save](apps/sandbox/src/sound.rs#L624) gardent toute la piste stéréo en `f32`, puis construisent un second tampon PCM. À 48 kHz, dix minutes demandent environ 346 Mo décimaux pour ces deux seuls tampons. Écrire le PCM par blocs, vérifier la capacité du format WAV et rejeter en amont les durées négatives, non finies ou hors limites. Comparer l’export octet par octet sur les chocs à cheval entre deux blocs.

## Reproduire les essais

Depuis la racine, dans PowerShell. Le fichier `Cargo.toml` active la LTO complète et une seule unité de génération de code en release. Le premier build du jeu a pris 8 min 10 s ici, en concurrence partielle avec les contrôles du workspace. Ce temps ne mesure pas le démarrage du jeu.

```powershell
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace --no-fail-fast > target/spage-audit-tests.log
cargo build --release -p sandbox --locked
cargo run --release -p sandbox
```

Le parcours d’export utilise le binaire release directement. Fermer la fenêtre avant les mesures de charge.

```powershell
$jeu = '.\target\release\sandbox.exe'
$scenes = 'chantier mur tour formes mou eau lave air etats fonte ebullition feu petrole explosion machine pile sodium rouille melange piston vapeur moteur mecanismes circuit aimant bobine roue'.Split(' ')
foreach ($scene in $scenes) {
    & $jeu $scene --seconds 0.5 --screenshot "target/audit-$scene-05.png"
    if ($LASTEXITCODE -ne 0) { throw "Échec de $scene" }
}
& $jeu mur --seconds 1 --screenshot target/audit-mur.png --son target/audit-mur.wav
& $jeu formes --seconds 2 --son target/audit-formes.wav --screenshot target/audit-formes.png
& $jeu circuit --seconds 1 --photo target/audit-circuit.png --passes 2
& $jeu chantier --seconds NaN --son target/audit-invalid.wav
& $jeu chantier --seconds -1 --son target/audit-negative.wav
```

Pour la charge, j’ai compilé le test avec `cargo test --release -p sandbox game_load --no-run --locked` puis lancé directement l’exécutable indiqué par Cargo avec `scene::load::game_load --exact --ignored --nocapture`. Pour répéter sur la version du dépôt actuellement ouverte, utiliser la commande équivalente ci-dessous dans une nouvelle session PowerShell.

```powershell
$env:ECO = '0'
$env:JEU = ''
cargo test --release -p sandbox game_load -- --ignored --nocapture
```

Pour évaluer un correctif, alterner les deux exécutables plusieurs fois sur la même machine. Relever les durées, les empreintes des poses, l’énergie et les recouvrements suivant les [règles de performance](.agents/rules/performance.md). Comparer une seule modification à la fois. Si les empreintes changent, analyser les écarts par rapport aux [cas de référence](.agents/validation/reference-cases.md) avant de retenir un gain. Un changement de mode éco modifie aussi le traitement des débris.

## Références de méthode

- Projet LAPACK, [*DGETRS*, section Purpose](https://netlib.org/lapack/explore-html/df/d36/group__getrs_gaacd7a8465c8cc0e4e8b88ba4b453630c.html), pour la séparation entre factorisation et résolution avec la même matrice. L’équivalence d’un changement de repère dans SPAGE doit être testée séparément.

- T. Kalibera et R. Jones, [*Rigorous Benchmarking in Reasonable Time*](https://kar.kent.ac.uk/33611/), ISMM 2013, résumé consulté. Distinguer la variabilité des exécutions de celle des scénarios. Les essais locaux ne fournissent pas d’intervalle de confiance.
- C. Cebenoyan, [*GPU Gems*, chap. 28, § 28.3.1](https://developer.nvidia.com/gpugems/gpugems/part-v-performance-and-practicalities/chapter-28-graphics-pipeline-performance), sur les synchronisations et le regroupement des appels de dessin. Les exemples concernent du matériel ancien. Aucun gain chiffré n’est extrapolé à SPAGE.
- Équipe winit, [*ControlFlow*, variantes Poll, Wait et WaitUntil](https://docs.rs/winit/0.30.13/winit/event_loop/enum.ControlFlow.html#variants), pour la boucle de fenêtre au repos.
