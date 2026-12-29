# SPAGE — Audit des performances du jeu

29 décembre 2026 · Windows · Ryzen 7 5800H, 16 processeurs logiques · Rust 1.100.0

L’audit porte sur la copie de travail locale à partir de `7df74d1`, avec les changements non validés présents lors des essais. Le hash seul ne reproduit donc pas cette version. Le périmètre couvre le jeu, ses échanges avec le moteur, le rendu et les tests de charge. Les propositions ci-dessous restent à mesurer avant intégration.

## Essais fonctionnels en release

| Essai | Résultat observé |
|---|---|
| 27 scènes de [main.rs](apps/sandbox/src/main.rs#L125), chacune pendant 0,5 s simulée (60 pas) | 27 sorties de code 0, 27 PNG décodables de 960 × 540 et d’empreintes distinctes. Inspection visuelle par sondage sur `mur`, `eau` et `roue`. |
| `mur` pendant 1 s, puis `formes` pendant 2 s, avec son et capture | Respectivement 0 et 234 bruits signalés. Pour `formes`, en-tête WAV stéréo 48 kHz, 16 bits, 384 000 octets de données, soit 2 s. Pas d’évaluation auditive. |
| Photo de `circuit` après 1 s | 33 corps, 2 passes, 1,69 s annoncée sur AMD Radeon(TM) Graphics. Circuit visible et image encore bruitée. Essai unique pendant d’autres travaux, sans valeur de référence pour le débit du jeu. |
| `chantier --seconds NaN` et `chantier --seconds -1`, avec `--son` | **Anomalie reproduite** sur les deux entrées. Code 0 et fichier de 44 octets, réduit à l’en-tête WAV. [L’analyse des arguments](apps/sandbox/src/main.rs#L269) accepte tout flottant que Rust sait lire. Exiger une durée finie et positive ou nulle, retourner le code 2 et tester l’absence de fichier en cas d’erreur. |

Ce contrôle court vérifie le démarrage, l’avancement et l’export des scènes. Il ne valide ni leur stabilité à long terme ni l’exactitude de toutes les lois physiques.

## Physique et temps de réponse

### Décomposer les pas les plus longs

Le [choix du solveur](apps/sandbox/src/scene.rs#L2439) dépend du niveau de précision et de la quantité de débris. Dans [resolve_contacts](crates/engine-core/src/simulation.rs#L1280), un essai rapide copie les états proposés. Le [rapport des masses](crates/engine-core/src/contact/fast.rs#L222), puis le [bilan d’énergie ou le recouvrement](crates/engine-core/src/simulation.rs#L1724) peuvent faire rejouer le pas par le chemin ordinaire. Le code confirme cette possibilité. Sa fréquence pendant les pics reste inconnue.

Sur les cinq départs de la scène la plus lente, journaliser en mémoire le nombre de contacts, la taille du plus grand groupe, les tentatives rapides, le motif des refus et les durées des phases de détection, résolution, séparation et rupture. Exporter après la mesure. Si les refus dominent, chercher à rejeter plus tôt les cas déjà incompatibles ou à mutualiser une préparation identique entre les deux chemins. Sinon, optimiser la phase effectivement dominante. Préserver les contrôles d’énergie et de pénétration.

### Mesurer le coût des pièces au repos

[Scene::step](apps/sandbox/src/scene.rs#L2153) appelle [motions](apps/sandbox/src/scene/noise.rs#L28) qui reconstruit une table par corps à partir de toutes les pièces. Plusieurs pièces soudées peuvent désigner le même corps. [falls](apps/sandbox/src/scene.rs#L2545) reparcourt les pièces, puis un autre parcours recherche les pièces trop éloignées. Même sans source, [attract](apps/sandbox/src/scene/magnetism.rs#L488) cherche les aimants et [conduct](apps/sandbox/src/scene/circuit.rs#L1494) peut parcourir tous les matériaux pour rechercher une batterie.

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
| [circuit_cost](apps/sandbox/src/scene/circuit.rs#L2325) appelle `electrify` puis [Scene::step](apps/sandbox/src/scene.rs#L2153), qui appelle aussi `electrify`. [magnet_cost](apps/sandbox/src/scene/magnetism.rs#L2018) fait de même avec `attract` et `electrify`. | Les états peuvent évoluer deux fois. Le premier chronomètre le tout, le second mesure uniquement les appels supplémentaires. Les résultats ne représentent pas un pas normal. | Instrumenter les appels à leur emplacement réel sous configuration de test. Vérifier sur 240 pas que les positions, courants et charges finales restent identiques avec et sans chronométrage. |
| [Graphics::draw](apps/sandbox/src/app.rs#L228) peut sortir sans présenter l’image. [Le compteur](apps/sandbox/src/app.rs#L1786) avance quand même. Le titre compte quant à lui des mises à jour et [sa minuterie](apps/sandbox/src/app.rs#L1052) inclut le temps passé au menu. | `--frames` peut surestimer les présentations. La première valeur après une longue pause au menu peut être trop faible. | Compter les appels à `present` aboutis, signaler séparément les acquisitions manquées et réinitialiser la fenêtre de mesure en quittant le menu. Tester une réduction et une restauration de fenêtre. |
| [game_load](apps/sandbox/src/scene/load.rs#L294) vérifie le recouvrement tous les dix pas et affiche les échecs de vitesse sans faire échouer le test. | Un pic transitoire peut passer inaperçu et un test vert peut masquer un jeu ralenti. | Garder le suivi de performance séparé des assertions physiques. Rejouer les cas critiques avec contrôle à chaque pas hors chronométrage. |

## Mémoire et robustesse

- **Relectures du laboratoire.** [Scene::picture](apps/sandbox/src/scene.rs#L2403) stocke la pose de chaque pièce, même fixe, [60 fois par seconde simulée](apps/sandbox/src/replay.rs#L19). Pour 1 000 pièces pendant 10 minutes, cela représente 36 millions de poses, soit au moins 1,296 Go pour les seuls champs (identifiant de 8 octets et 7 flottants de 4 octets). C’est une estimation hors alignement, image initiale et maillages. Tester des images clés avec stockage des seules poses modifiées entre elles. Vérifier les sauts arrière, les fractures, la lecture des anciens fichiers et l’identité des poses reconstruites.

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

## Références de méthode

- T. Kalibera et R. Jones, [*Rigorous Benchmarking in Reasonable Time*](https://kar.kent.ac.uk/33611/), ISMM 2013, résumé consulté. Distinguer la variabilité des exécutions de celle des scénarios. Les essais locaux ne fournissent pas d’intervalle de confiance.
- C. Cebenoyan, [*GPU Gems*, chap. 28, § 28.3.1](https://developer.nvidia.com/gpugems/gpugems/part-v-performance-and-practicalities/chapter-28-graphics-pipeline-performance), sur les synchronisations et le regroupement des appels de dessin. Les exemples concernent du matériel ancien. Aucun gain chiffré n’est extrapolé à SPAGE.
- Équipe winit, [*ControlFlow*, variantes Poll, Wait et WaitUntil](https://docs.rs/winit/0.30.13/winit/event_loop/enum.ControlFlow.html#variants), pour la boucle de fenêtre au repos.
