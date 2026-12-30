# SPAGE — Audit des performances et du réalisme physique

29–30 décembre 2026 · Windows · Ryzen 7 5800H, 16 processeurs logiques · Rust 1.100.0

**Deux ralentissements dominent.** Sur Bobine, la version du 30 décembre ralentit encore après le démarrage. Sur un mur maçonné, la recherche de volumes fermés peut rester active plusieurs secondes après l’endormissement des briques. La première mesure à suivre est le temps nécessaire pour faire avancer la physique de 250 ms.

**Sur `309fba6`**, 933 tests réussissent sans échec, 75 sont ignorés par défaut. Le [test expérimental de flottaison](#comparaison-avec-une-expérience-publiée) et les [deux passages de charge](#charge-physique-mesurée) ont également réussi séparément. Cinq scénarios de charge sur neuf atteignent la vitesse cible. Les mesures du 30 décembre utilisent une compilation optimisée sans LTO.

L’inventaire couvre les 15 paquets du [workspace](Cargo.toml). La revue approfondie cible les chemins exécutés par le jeu, les solveurs, les modes de précision, les tests et les exports. Elle s’appuie sur le [README](README.md), la [feuille de route](.agents/project/roadmap.md), les [cas de référence](.agents/validation/reference-cases.md) et l’[audit du 22 décembre](docs/SPAGE_Audit_Technique_2026-12-22.md). Le code de production reste inchangé. Les pistes proposées n’ont pas encore de gain mesuré après correction.

## Priorités

| Ordre | Constat | Première action et preuve attendue |
|---|---|---|
| 1 | Sur `309fba6`, deux secondes de Bobine prennent **63,32 à 63,68 s** sans affichage. | Tester la bobine et le tube de cuivre séparément. Distinguer induction, réponse du fer et actualisation des contacts. |
| 2 | Mur de 100 briques endormi, 200 recherches de cavités sur 60 pas. Plus de **99 %** du temps dans ces recherches sur la fenêtre tardive. | Éviter les recherches négatives identiques. Vérifier la fermeture par un couvercle mobile et le réveil après impact. |
| 3 | Eau, Mou et Roue dépassent le budget dans les deux profils du 29 décembre. En fenêtre, Eau et Lave peuvent afficher plus de 60 images/s tout en ralentissant le temps simulé. | Mesurer les sous-pas, le temps entre lots et le coût de la vue. Étendre les tests de charge à ces scènes. |
| 4 | Sur le décor de 3 000 cubes, quatre traitements du jeu occupent environ **38 %** du pas. | Réutiliser les données de mouvement et cibler les corps concernés. Comparer les bruits, les chutes et les réveils. |
| 5 | Sur Formes, la lumière directe ramène l’affichage à **28–31 images/s**, physique à 99–100 %. | Mesurer les passes GPU et leur synchronisation. Vérifier ombres et transparences à résolution identique. |

À 120 Hz, les [règles de performance](.agents/rules/performance.md) donnent **8,33 ms pour tout le pas**. Pour tenir 90 % sur le pire quart de seconde simulé, chaque fenêtre glissante de 30 pas doit prendre au plus **277,78 ms**. Distinguer ce seuil du coût moyen, du débit d’affichage et du délai entre une commande et son effet visible. Le laboratoire peut prendre davantage de temps.

## Réalisme physique vérifié sur 309fba6

**Bilan.** Les contrôles de mécanique simple retrouvent les valeurs analytiques à l’erreur d’intégration prévue. La cuve fermée, le piston et les rails fournissent des résultats quantitatifs dans les tolérances du jeu. La fidélité dépend du système et du réglage. Une seconde simulée ne représente pas toujours une seconde d’évolution thermique. Il manque encore des mesures de référence pour quantifier le réalisme global des scènes complexes.

### Calculs indépendants à partir des exports

Exécutable `simulation-cli` recompilé sans sondes. Les résultats sont comparés à temps simulé égal, en unités SI, selon les [règles numériques](.agents/rules/numerical-accuracy.md) et les [valeurs de contrôle](.agents/validation/reference-cases.md#chute-libre-et-convergence).

| Expérience | Référence | Observé et interprétation |
|---|---|---|
| Chute libre depuis 30 m, durée 2 s, sans air | Avec `g = 9,81 m/s²`, `z = 30 − gt²/2 = 10,38 m` et `v_z = −19,62 m/s` | Verlet à 120 Hz retrouve les deux à moins de 10⁻¹⁰ dans leurs unités. Euler semi-implicite donne 10,29825 m, soit 81,75 mm trop bas. Le [jeu](apps/sandbox/src/scene.rs#L1039) sélectionne explicitement ce dernier pour Mou. L’écart du test libre ne prédit pas celui de la mousse en contact. |
| Même chute, Euler semi-implicite | Erreur verticale `−gTh/2` pour ce cas | À 20, 10 et 5 ms, erreurs de −196,2, −98,1 et −49,05 mm. Rapport 2 à chaque division du pas, dans [1,99, 2,01]. À 10 ms, mêmes résultats pour 1 et 3 kg. |
| Projectile, durée 1 s, pas 10 ms | Position continue (5, −1, 10,095) m | (5, −1, 10,04595) m et vitesse (4, −3, −4,81) m/s. Le décalage vertical de −49,05 mm correspond à l’intégrateur semi-implicite. |
| Oscillateur libre, période 1 s, amplitude 1 m | Au quart de période, `x = 0` et `v = −2π m/s` | Aux pas de 10, 5 et 2,5 ms, erreurs combinées de 0,031694, 0,015775 et 0,007870 m. Les trois valeurs respectent la marge de 10⁻⁶ m sur l’erreur prévue. |
| Premier rebond, rayon 0,1 m, restitution 0,8 | La [CLI](apps/simulation-cli/src/main.rs#L222) place le centre à 1 m. La chute libre fait 0,9 m. La hauteur du centre au sommet vaut `0,1 + 0,8² × 0,9 = 0,676 m`. | Avec Verlet, maximum échantillonné de 0,675747 m à 120 Hz, 0,675997 m à 1 ms et 0,676000 m à 0,1 ms. Le [test unitaire](crates/physics-dynamics/tests/collisions.rs#L102) démarre à 1,1 m et mesure le bas de la balle. Ses 0,64 m sont cohérents avec ce départ différent. |

La hauteur du rebond est calculée en combinant le rapport des vitesses au choc et la chute sans dissipation en vol. L’erreur sur un maximum échantillonné inclut l’instant de lecture. Pour l’oscillateur, l’erreur est `√(x² + ((v + 2π)/(2π))²)` avec les unités du cas. Voir OpenStax, *University Physics*, vol. 1, [§ 3.5, chute libre](https://openstax.org/books/university-physics-volume-1/pages/3-5-free-fall) et [§ 15.1, oscillateur linéaire](https://openstax.org/books/university-physics-volume-1/pages/15-1-simple-harmonic-motion).

### Mesures dans les scènes du jeu

- **Cuve et flottaison.** Après 8 s, le [cube de pin](apps/sandbox/src/scene/chamber.rs#L1671) de 20 cm s’enfonce de 90,82 mm. À l’équilibre, pour [500 kg/m³](crates/physics-structures/src/material.rs#L224) dans une eau à 998 kg/m³, le tirant d’eau attendu est `0,2 × 500 / 998 = 0,10020 m`. Écart de **−9,37 %**, dans la tolérance de 15 %. Le cube d’acier reste au fond à 5 mm près. Pour séparer oscillation résiduelle et biais géométrique, comparer la moyenne des deux dernières secondes à plusieurs résolutions, et relever l’inclinaison du cube. La formule suppose un cube horizontal à l’équilibre. Voir OpenStax, [vol. 1, § 14.4, principe d’Archimède](https://openstax.org/books/university-physics-volume-1/pages/14-4-archimedes-principle-and-buoyancy).
- **Air enfermé.** Dans le [coffre soudé](apps/sandbox/src/scene/chamber.rs#L1380), après 10 s, volume 0,048 m³, fuite nulle, température 334,998 K et pression 115 789,56 Pa. La relation `P = 101325 × T / 293,15` donne la même pression à l’arrondi près pour une masse fixe de gaz parfait à volume constant. Cela vérifie la cohérence interne de la loi. La vitesse réelle d’échauffement demanderait une comparaison calorimétrique. Voir OpenStax, [vol. 2, § 2.1, gaz parfait](https://openstax.org/books/university-physics-volume-2/pages/2-1-molecular-model-of-an-ideal-gas).
- **Piston.** Le [test sur 20 s](apps/sandbox/src/scene/chamber.rs#L1343) conserve `PV/T` à 10⁻⁹ près en relatif. La surpression moyenne est de 4 236 Pa avant chauffe, contre 4 236,28 Pa pour le poids seul sur 0,16 m². Dans la dernière seconde, elle atteint 4 446 Pa avec le frottement du joint, dans la marge de 3 % du modèle. La hauteur moyenne passe de 0,5015 m à 0,5629 m entre les fenêtres commençant à 5 et 19 s.
- **Barre sur rails.** Sur la copie instrumentée antérieure, 42 tests ciblés réussis, quatre ignorés et un échec. La barre parcourait 9,19 mm. Sur `309fba6` sans sondes, le [même test](apps/sandbox/src/scene/magnetism.rs#L1937) réussit avec 2 201,39 A et 21,39 N vers l’avant à 0,05 s, puis **353,71 mm** parcourus en 0,45 s, pour un seuil supérieur à 200 mm. Les sources et l’instrumentation ont changé entre les essais. L’écart ne permet pas d’attribuer la correction à une seule cause. Le seuil vérifie le fonctionnement du montage. Pour le calibrer, intégrer la force le long du conducteur dans le champ local, puis comparer l’impulsion à la variation de quantité de mouvement en incluant les frottements. Voir OpenStax, [vol. 2, § 11.4, force magnétique sur un conducteur](https://openstax.org/books/university-physics-volume-2/pages/11-4-magnetic-force-on-a-current-carrying-conductor).

### Comparaison avec une expérience publiée

Le test long [de la sphère flottante](crates/physics-fluids/tests/bodies.rs#L221), ignoré par défaut, a été exécuté séparément et **réussi** en 306 s. Il compare les deux premiers creux et le sommet intermédiaire pour chacun des trois lâchers d’une sphère de 30 cm, avec 12 mailles par diamètre. M. B. Kramer et al., [*Highly Accurate Experimental Heave Decay Tests with a Floating Sphere*](https://www.mdpi.com/1996-1073/14/2/269), *Energies* 14, 269 (2021), décrivent le montage et les hauteurs de lâcher (fig. 1 à 3). Les extrema expérimentaux viennent des [valeurs de l’essai 1 reprises dans le dépôt](.agents/validation/reference-cases.md#L655). Les données brutes du laboratoire n’ont pas été retraitées.

| Lâcher | Instant du premier sommet, expérience / calcul | Hauteur du sommet divisée par celle du lâcher, expérience / calcul | Excès en hauteur |
|---|---:|---:|---:|
| 3 cm | 0,766 / 0,7635 s | 0,630 / 0,6838 | +1,61 mm |
| 9 cm | 0,784 / 0,7763 s | 0,640 / 0,6934 | +4,81 mm |
| 15 cm | 0,818 / 0,8204 s | 0,669 / 0,7021 | +4,97 mm |

Sur les neuf extrema, l’écart maximal sur les instants est d’environ **1,25 %** pour une limite de 1,5 %. Le plus grand écart absolu de hauteur normalisée vaut **0,0538** pour une limite de 0,07. Les trois premiers sommets sont trop hauts. Avant de modifier l’amortissement, vérifier séparément l’effet du pas, de la taille des mailles et de la cuve sur la période et la décroissance de l’amplitude. Une seule série expérimentale par hauteur ne permet pas de généraliser aux vagues, aux éclaboussures ou aux autres formes.

### Limites à montrer au joueur et au laboratoire

| Sujet | Ce qui change l’interprétation | Amélioration proposée |
|---|---|---|
| Temps thermique | [Chauffe des pièces](apps/sandbox/src/settings.rs#L193) accélérée par défaut d’un [facteur 30](apps/sandbox/src/scene/fire.rs#L55). Les bassins de [lave et d’aluminium](apps/sandbox/src/scene/water.rs#L537) annoncent déjà ×300 et ×30. [Le réglage de chauffe](apps/sandbox/src/scene.rs#L1314) agit sur le feu et les pièces. Les bassins ont leurs propres facteurs. La [batterie](.agents/knowledge/physics/electromagnetism/circuits.md) garde son temps thermique propre. | Inscrire chaque facteur dans les exports et relectures. Présenter les durées physiques uniquement pour les systèmes en temps réel ou après calibration. Vérifier les changements de phase avec la même puissance et la même énergie injectée. |
| Passage au niveau maximal | [set_precision](apps/sandbox/src/scene.rs#L1283) reconstruit notamment l’eau, l’air et le bloc mou en franchissant le niveau maximal. Certains réglages et pièces chaudes sont repris. L’état complet des champs ne l’est pas. | Pour le jalon F4, choisir le niveau avant le départ ou transférer les états. Vérifier volume, quantité de mouvement, énergie et déformation avant et après le changement à temps simulé constant. |
| Petits fragments | En mode éco, les [débris à sens unique](.agents/knowledge/physics/mechanics/debris.md) ne se transmettent pas les chocs entre eux et ne repoussent pas les gros corps. | Quantifier la masse simplifiée et l’écart d’impulsion sur une démolition identique. Pour G2, évaluer aussi l’influence et la vitesse d’approche avant de simplifier un corps éloigné. |
| Aimants et courants | L’[ADR 0052](.agents/design/adr/0052-shared-momentum-and-finer-iron.md) signale un freinage surestimé à très grande vitesse et l’absence de rétroaction d’une plaque isolée sur le circuit. Les [références](.agents/validation/reference-cases.md#L831) indiquent 79 à 92 % de la force de l’aimant image selon l’entrefer. | Mesurer séparément force statique, freinage et énergie dissipée. Publier l’erreur par distance et vitesse. Ces limites sont documentées par le projet et n’ont pas toutes été remesurées ici. |

## Profilage des scènes et du moteur

### Bobine sur la version du 30 décembre

**Résultat confirmé sans sondes.** Sur `309fba6`, le jeu met **63,32 à 63,68 s** pour produire deux secondes de Bobine sans fenêtre. Le chronométrage externe comprend le lancement, la construction de scène, la simulation, la préparation audio et l’écriture du WAV. Les six sorties indiquent zéro bruit. Aucun rendu 3D n’est demandé. Ce test localise le problème hors de la présentation graphique, sans attribuer tout le temps à une fonction précise.

| Durée demandée | Nombre de pas | Temps observés, par ordre de passage pour chaque durée |
|---|---:|---:|
| 0 s | 0 | 609 et 90 ms |
| 0,25 s | 30 | 9 773 et 10 029 ms |
| 2 s | 240 | 63 677 et 63 317 ms |

Les deux séquences ont été lancées dans l’ordre 0 / 0,25 / 2 puis 2 / 0,25 / 0 s. L’écart entre les exécutions de 2 et 0,25 s représente **53,29 à 53,90 s** de plus pour 210 pas supplémentaires, soit environ 254–257 ms par pas supplémentaire, frais d’export inclus. Les moyennes des deux durées proviennent de processus séparés. Elles ne donnent pas la distribution des pas. Le coût persiste bien au-delà des 30 premiers pas sur cette version. Le profil antérieur décrit donc imparfaitement le problème actuel.

**Vérification prioritaire.** La [scène Bobine](apps/sandbox/src/scene.rs#L1124) contient aussi un aimant dans un tube de cuivre. Mesurer séparément la bobine seule, le tube seul, puis les deux réunis, sans modifier les conditions initiales. Sur chaque tranche de 30 pas, compter les changements de contacts électriques, les mailles et les appels à [rewire](apps/sandbox/src/scene/circuit.rs#L1710), [settle](apps/sandbox/src/scene/circuit.rs#L806), [whirl](apps/sandbox/src/scene/circuit.rs#L1079) et [induce](apps/sandbox/src/scene/magnetism.rs#L1630). Relever courant du circuit, énergie dissipée, position et vitesse de l’aimant. Une réutilisation de calcul devra préserver l’établissement du courant et le freinage.

### Périmètre du profilage antérieur et limites des comparaisons

Le profilage du 29 décembre utilise une copie locale de `4c18696` avec les changements électriques en cours avant l’[ADR 0052](.agents/design/adr/0052-shared-momentum-and-finer-iron.md). Les [sondes de mesure](benchmarks/profilage-jeu.patch) ont été consignées dans `da6616a`. Les contrôles sans sondes du 30 décembre portent sur `309fba6`, qui modifie notamment les contacts, le fer et les circuits. Les mesures antérieures restent des diagnostics à revalider. La compilation de diagnostic est optimisée, sans LTO, avec huit unités de génération de code. Les temps ne sont pas directement comparables à la release standard présentée plus bas.

Deux passages de **7 440 pas chronométrés chacun**. Chaque passage comprend quatre familles de charge, dont cinq départs décalés du mur frappé, puis 240 pas dans chacune des 27 scènes initiales. Les 37 empreintes de poses finales concordent entre passages. Elles ne couvrent ni les vitesses ni les champs, les courants ou la température. Le chronomètre entoure [Scene::step](apps/sandbox/src/scene.rs#L2159), sans joueur, rendu, sortie sonore ou vérification d’énergie. Une vue sur deux pas est chronométrée séparément. La dispersion est parfois forte, notamment sur Air et Lave. Deux passages ne permettent pas d’en identifier la cause.

| Scène | Moyenne du pas (ms), essais 1 / 2 | Pire fenêtre de 30 pas (ms), essais 1 / 2 | Zone à examiner |
|---|---:|---:|---|
| Bobine | 28,94 / 20,88 | 6 570 / 4 714 | Établissement du courant |
| Mou | 9,95 / 10,68 | 507 / 679 | Avant `attract`, dont le couplage déformable |
| Roue | 11,72 / 9,70 | 403 / 356 | `attract`, qui inclut une partie du circuit |
| Eau | 7,82 / 7,93 | 328 / 326 | Calcul fluide et couplage dans `advance` |
| Lave | 29,63 / 5,83 | 1 600 / 251 | Même chemin, forte variabilité |
| Air | 34,30 / 5,21 | 1 706 / 276 | Même chemin, forte variabilité |
| Feu | 14,47 / 3,58 | 810 / 172 | `burn`, avec les gaz et échanges thermiques |
| Mécanismes | 7,12 / 3,09 | 262 / 118 | Avancement des corps et assemblages |
| Formes | 0,36 / 0,51 | 19 / 27 | Témoin léger sans rendu |

Sur les 27 scènes, quatre dépassent 277,78 ms aux deux passages et sept à un seul passage (Lave, Air, Fonte, Ébullition, Feu, Pétrole et Moteur). Les seize autres restent en dessous sur ces trajectoires de deux secondes. Un départ sans interaction ne sollicite pas tous les systèmes d’une scène.

### Murs maçonnés et recherche de cavités

Deux mesures ciblées supplémentaires, sans construction de vue entre les pas. Les fenêtres débutent après les [10 pas de préparation](apps/sandbox/src/scene/load.rs#L116) et le décalage indiqué. Le nombre d’appels est celui de chaque passage. Le temps de recherche est **inclus** dans le temps total.

| Mur et décalage | Pas | Appels à `look_around` | Total moyen (ms/pas) | Recherche seule (ms/pas) |
|---|---:|---:|---:|---:|
| 60 briques, début | 60 | 102 | 6,73 / 8,27 | 4,97 / 6,23 |
| 60 briques, +540 | 60 | 120 | 7,12 / 11,92 | 6,98 / 11,72 |
| 60 briques, +780 | 60 | 0 | 0,034 / 0,032 | 0 / 0 |
| 100 briques, début | 60 | 112 | 13,83 / 16,35 | 8,85 / 10,99 |
| 100 briques, +540 | 60 | 200 | 22,05 / 25,64 | 21,83 / 25,39 |
| 100 briques, +780 | 60 | 0 | 0,057 / 0,051 | 0 / 0 |
| 60 briques, choc centré | 120 | 222 | 10,40 / 11,40 | 6,74 / 7,70 |
| Décor de 3 000 cubes | 120 | 0 | 8,09 / 10,05 | 0 / 0 |

**Pourquoi ce coût disparaît.** [confine](apps/sandbox/src/scene/chamber.rs#L1172) examine une pièce en attente et inscrit certains échecs dans `ajar`. [Chambers::step](apps/sandbox/src/scene/chamber.rs#L351) les réessaie tous les 30 pas. Avec un compteur initial de 20 et une sortie au-delà de 40, une pièce restée ouverte peut encore déclencher 21 tentatives. Chaque [recherche](apps/sandbox/src/scene/chamber.rs#L225) essaie jusqu’à quatre tailles de maille, reconstruit les parois et [explore le vide](crates/physics-coupling/src/cavity.rs#L267). À +540, les 101 pièces sont endormies en fin de fenêtre et le profil général ne compte aucune résolution d’efforts mise en cache. À +780, les tentatives sont épuisées. Cet écart entre fenêtres décrit le mécanisme actuel et ne chiffre aucun gain futur.

**Premier essai à réaliser.** Réutiliser la liste ordonnée des parois pendant le même pas. Mémoriser ensuite seulement les échecs géométriques avérés tant que les entrées de la recherche sont strictement identiques. Commencer par une invalidation globale sur déplacement, rotation, ajout, suppression, fracture, changement de forme, de bassin ou de conditions de recherche. Garder les échéances et distinguer un vide ouvert d’une cavité déjà connue. Ne jamais suspendre le calcul de pression, de fuite ou de chaleur dans un volume existant. Une pièce endormie peut être rejointe par un couvercle mobile.

**Validation.** Comparer le premier pas de fermeture, les volumes, la pression, la masse d’eau, l’instant de rupture et les forces aux [cas de gaz enfermé](.agents/knowledge/physics/thermodynamics/enclosed-gas.md). Ajouter un couvercle qui tombe après plusieurs tentatives, une nouvelle paroi posée pendant le sommeil, puis une ouverture par choc. Rejouer les cinq départs du mur et les trois fenêtres de repos.

### Bobine et Roue avant l’ADR 0052

Sur les 30 premiers pas de Bobine, les deux essais ciblés donnent **162,80 et 159,11 ms/pas**. [conduct](apps/sandbox/src/scene/circuit.rs#L1649) en prend 159,97 et 156,13. Dans cette durée, le groupe `settle` avec balayage et éventuelle seconde résolution prend 153,07 et 148,83 ms. Le seul `solve_slowly` représente 13,44 et 14,60 ms. Les 30 pas suivants coûtent en moyenne 2,15 et 2,45 ms **par pas**. Sur cette copie, le pic se concentrait dans la mise en route. La révision du 30 décembre nécessite un nouveau découpage des temps au-delà des premiers pas. Les compteurs imbriqués ne doivent pas être additionnés.

- **Bobine.** Décomposer [hold_back](apps/sandbox/src/scene/circuit.rs#L1190) en construction des chemins, mise à jour des flux, réponse du fer et résolution. Compter les lignes d’inductance déjà réutilisées. Tester la réutilisation des seules contributions géométriques invariantes. Conserver l’effet des contacts qui s’ouvrent, de la température, de la saturation et de l’historique du champ.
- **Roue.** Sur les huit blocs de 30 pas de chaque passage, le coût dure. Les moyennes par bloc s’étendent de 8,37 à 13,72 ms. La partie `magnetic_pieces` et `magnetic_forces` reste sous 0,07 ms par pas en moyenne par bloc. Détailler d’abord induction, freinage et circuit. Vérifier couple, courant, vitesse angulaire et dissipation sur un tour complet. L’ADR 0052 annonce déjà des changements sur ce chemin.

### Décor et coûts du jeu

Sur `decor-3000`, 2 998 pièces dorment à la fin. Les moyennes des deux passages donnent 0,51 / 0,73 ms pour [motions](apps/sandbox/src/scene/noise.rs#L28), 1,15 / 1,68 ms pour [listen](apps/sandbox/src/scene/noise.rs#L44), 0,39 / 0,62 ms pour les chutes et 0,63 / 0,90 ms pour les pièces lointaines. Ce total de **2,68 / 3,92 ms** sur 7,13 / 10,26 ms justifie de partager les données par corps et de mesurer le coût des appuis sonores. La [vue](apps/sandbox/src/scene.rs#L2592) ajoute séparément 1,49 / 2,36 ms par instantané. Vérifier le tout premier contact de réveil avant d’omettre un corps endormi.

### Multicœur et déformation

Quatre exécutions du programme [benchmarks](benchmarks/src/main.rs#L77) dans l’ordre 1, 8, 8, 1 fils, graine 7. Le tableau donne les deux moyennes par configuration en ms/pas, avec préparation et observation hors chronométrage. Les quatre empreintes de chaque scénario sont identiques. Les durées d’une configuration sont indiquées dans leur ordre d’exécution.

| Cas | Pas par essai | 1 fil | 8 fils | Décision proposée |
|---|---:|---:|---:|---|
| `ef-24576` | 8 | 82,18 / 87,41 | 45,33 / 41,99 | Exploiter le parallélisme du grand maillage. Prolonger la série avant de fixer un seuil. |
| `mou-192` | 240 | 12,99 / 13,75 | 13,51 / 13,25 | Pas de bénéfice net démontré. Examiner les contacts et les allocations avant d’ajouter des fils. |
| `tas-60` | 120 | 3,74 / 3,67 | 2,84 / 3,12 | La moyenne baisse, le p95 monte de 6,49–7,02 à 7,22–9,31 ms. Quatre pas non convergés sur 120 dans chaque exécution. |
| `sommeil-1000` | 75 | 9,58 / 9,39 | 8,67 / 8,96 | Isoler l’entrée en sommeil du repos prolongé. Le scénario inclut les deux. |

Pour `tas-60`, le recouvrement maximal affiché reste à 9,96 × 10⁻⁷ m. Examiner les quatre pas concernés, avec résidus et énergie, avant de réduire le nombre d’itérations. Pour `mou-192`, la hausse maximale indiquée est 2,12 J sur un pas. Établir le bilan incluant le travail de contact et l’énergie élastique avant d’interpréter cette valeur.

Les [ADR 0021](.agents/design/adr/0021-compute-in-the-core.md), [0023](.agents/design/adr/0023-gpu-for-physics.md) et [0024](.agents/design/adr/0024-simulmax-and-optimix-as-settings.md) orientent les essais. Comparer les seuils de parallélisation par taille de lot en conservant l’ordre des réductions et les calculs physiques en `f64`. Le grand cas de laboratoire ne fixe pas le budget pour tous les systèmes du jeu.

### Optimisations locales à tester

Ces propositions viennent de la lecture du code. Leur coût individuel reste à mesurer.

| Zone | Travail évitable ou risque | Test et garde-fou |
|---|---|---|
| [Déformables](crates/physics-deformable/src/contact.rs#L674) | `face_gaps` filtre déjà les obstacles par triangle mais recrée la liste complète d’indices à chaque face et clone la sélection. Construire la liste une fois par appel. | Compter allocations, faces et distances évaluées sur `mou-192`. Comparer les points retenus, la compression, le glissement et le rebond. |
| [Couplage solide](crates/physics-coupling/src/lib.rs#L300) | La boucle parcourt toutes les impulsions par corps. Elle calcule `ids.contains` avant de filtrer le corps et même si `predict` est faux. Déplacer cette recherche en dernier, après le test de `!predict`. | Comparer les charges sur plusieurs étages de cubes. Préserver l’ordre d’addition et le [retour à l’état précédent](crates/physics-coupling/src/lib.rs#L258), déjà présent. |
| [Liquides et air](crates/physics-coupling/src/floating.rs#L354) | Un état de départ est cloné puis recopié par passe. [La surface libre](crates/physics-fluids/src/surface.rs#L764) recopie aussi état et vitesses lors des essais. Réutiliser les capacités des tampons en gardant un instantané intact. | Relever octets copiés, sous-pas refusés, passes et itérations de [projection](crates/physics-fluids/src/surface.rs#L1147). Contrôler masse, divergence, impulsion, hauteur de vague et restauration après échec. |
| [Feu](apps/sandbox/src/scene/fire.rs#L532) et [chimie](crates/physics-chemistry/src/solution.rs#L251) | Les tableaux d’alimentation et d’étincelles sont recréés. L’équilibrage chimique copie des états d’essai. Distinguer coûts des gaz, du rayonnement et des réactions. | Réutiliser les tableaux remis à zéro si les allocations pèsent. Comparer matière, énergie, extinction et absence de résidus d’un pas au suivant. |
| [Thermique des solides](crates/physics-deformable/src/thermal.rs#L121) | Les gradients géométriques sont recalculés à chaque application de l’opérateur. Précalculer les quatre vecteurs coûterait environ 2,25 Mio supplémentaires pour 24 576 tétraèdres. | Comparer calcul et mémoire sur une barre chauffée. Vérifier flux, température, dilatation et dépendance au maillage. Le cas dynamique seul ne mesure pas ce coût. |
| [Sortie sonore](apps/sandbox/src/sound.rs#L532) | La capacité initiale de 256 voix ne borne pas le vecteur. Des allocations ou libérations peuvent survenir dans le rappel audio. Les [obstacles](apps/sandbox/src/physics.rs#L75) sont préparés même quand le laboratoire n’envoie pas ces bruits au haut-parleur. | Tester un recyclage hors du rappel et éviter le travail acoustique inutile quand la sortie est inactive. Rejouer un effondrement et relever retards, voix actives et pertes. Voir PortAudio, [précautions sur les rappels](https://portaudio.com/docs/v19-doxydocs/writing_a_callback.html), principe général appliqué ici à CPAL. |

Les [ondes](crates/physics-waves/src/field.rs#L109) permutent déjà leurs tampons. La [CLI](apps/simulation-cli/src/main.rs#L489) tamponne déjà l’écriture. Séparer durée du calcul et volume de sortie avant d’envisager un échantillonnage optionnel des exports. Ces pistes viennent après les postes mesurés.

### Cadence entre le moteur et la fenêtre

Le [fil de physique](apps/sandbox/src/physics.rs#L87) restitue la scène après un lot. [App::advance](apps/sandbox/src/app.rs#L872) récupère son résultat, traite les commandes, appelle `glide.arrive`, reconstruit la vue puis envoie le lot suivant. Si le résultat arrive juste après l’interrogation, le fil peut attendre la prochaine mise à jour. Lorsque le plafond de pas est atteint, `pending` est remis à zéro. Cette attente potentielle n’est pas comprise dans la durée des pas indiquée par le titre.

1. Horodater fin du lot, collecte, fin de la vue, départ du lot suivant et présentation. Distinguer retard abandonné et attente sans travail demandé. Comparer les p95 avec et sans lumière directe.
2. Si le délai de collecte domine, réveiller la boucle à la fin d’un lot quand du travail reste dû. Garder un seul propriétaire de la scène, le pas fixe, la pause et l’ordre des commandes.
3. Si la vue domine, conserver le maillage de [surface](apps/sandbox/src/scene/water.rs#L597) entre mises à jour effectivement identiques. Les [cadences](apps/sandbox/src/scene/water.rs#L249) sont d’un calcul sur deux pas pour l’eau ordinaire, un sur trois pour la lave et un par pas en précision maximale. Invalider aussi lors d’un versement, d’une fonte ou d’un changement visuel. Mesurer séparément la construction des vues, qui atteint 0,64–0,65 ms pour Eau et 1,89–3,67 ms pour Lave dans les sondes.

### Rendu hors écran

Un passage par test sur la copie instrumentée, adaptateur demandé en mode haute performance, sans présentation à l’écran. Ces deux tests utilisent des scènes différentes. Les durées incluent l’attente des commandes GPU et ne mesurent pas exclusivement le temps passé sur la carte.

| [Rendu ordinaire](apps/sandbox/src/live.rs#L683) | 960 × 540 | 480 × 270 |
|---|---:|---:|
| 10 corps | 0,71 ms/image | 0,59 ms/image |
| 2 000 corps | 2,64 ms/image | 2,25 ms/image |

| [Éclairage direct](apps/sandbox/src/live.rs#L606), 960 × 540 | Durée par image sur 60 images | Préparation CPU mesurée à part sur 10 répétitions |
|---|---:|---:|
| 12 corps | 15,2 ms | 0,0 ms à la précision affichée |
| 192 corps | 16,7 ms | 0,3 ms |
| 2 040 corps | 34,1 ms | 3,1 ms |

Sur Formes, le classement CPU seul ne suffit pas à expliquer le ralentissement. Mesurer calcul de lumière, filtrage, envoi et attente. Sur les grands décors, [matches](apps/sandbox/src/live.rs#L139) peut reparcourir tout le suffixe pour chaque objet absent après remplacement de scène. Tester une invalidation explicite lors d’un changement complet, puis des identifiants stables pour les changements partiels. Réutiliser les géométries immuables de [la scène optique](apps/sandbox/src/photo.rs#L229) si les mesures le justifient. Une surface déformée doit invalider sa géométrie même si son identifiant reste inchangé.

## Versions et contrôles

- **30 décembre, `309fba6`, sans instrumentation.** `cargo test --workspace` en release de diagnostic donne **933 réussis, 0 échec, 75 ignorés**, dont 212 réussis et 29 ignorés dans le jeu. Le test long de Kramer a ensuite été validé séparément. Les six contrôles en scène et le test des rails relancés avec traces ont réussi. Formatage et Clippy n’ont pas été relancés sur cette révision. La commande détaillée et le profil figurent dans [Reproduire les essais](#reproduire-les-essais).

- **Copie de travail initiale** sur `7df74d1` avec modifications locales. Formatage et Clippy réussis. Sur le workspace, **927 tests réussis, 0 échec, 75 ignorés**, dont 206 réussis et 29 ignorés dans le jeu. Les tests de la CLI sont inclus. Les captures, les exports et le binaire de charge ont également été compilés depuis cette copie.
- **Changement en cours d’audit.** Les sources de `scene.rs`, `scene/chamber.rs` et `contact/separation.rs` ont changé après la compilation des tests. La révision `4c18696` contient ces changements. Les chiffres précédents ne certifient donc pas cette révision. Les liens de code visent les fichiers du dépôt et peuvent évoluer avec les révisions.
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

**Deux ralentissements distincts.** Sur Formes, le calcul physique suit encore le temps réel avec la lumière directe. L’interface indiquait déjà une taille de rendu de 35 % sur une capture. Sur Eau et Lave, l’affichage reste à 60 images/s ou plus alors que le temps simulé prend du retard. Il faut suivre les deux indicateurs. Le titre rapporte le coût moyen des pas livrés par le [fil de physique](apps/sandbox/src/physics.rs#L51), sans compter le délai de reprise par le fil principal. Sur ces deux scènes, mesurer séparément le calcul du fluide, la production de [la surface](apps/sandbox/src/scene/water.rs#L597), la construction de [la vue](apps/sandbox/src/scene.rs#L2592) et le temps entre deux lots. Les mesures hors écran montrent qu’une partie du retard existe déjà dans le calcul d’Eau. La part supplémentaire liée à la fenêtre reste à isoler.

## Essais fonctionnels en release

| Essai | Résultat observé |
|---|---|
| 27 scènes de [main.rs](apps/sandbox/src/main.rs#L125), chacune pendant 0,5 s simulée (60 pas) | 27 sorties de code 0, 27 PNG décodables de 960 × 540 et d’empreintes distinctes. Inspection visuelle par sondage sur `mur`, `eau` et `roue`. |
| `mur` pendant 1 s, puis `formes` pendant 2 s, avec son et capture | Respectivement 0 et 234 bruits signalés. Pour `formes`, en-tête WAV stéréo 48 kHz, 16 bits, 384 000 octets de données, soit 2 s. Pas d’évaluation auditive. |
| Photo de `circuit` après 1 s | 33 corps, 2 passes, 1,69 s annoncée sur AMD Radeon(TM) Graphics. Circuit visible et image encore bruitée. Essai unique pendant d’autres travaux, sans valeur de référence pour le débit du jeu. |
| `chantier --seconds NaN` et `chantier --seconds -1`, avec `--son` | **Anomalie reproduite** sur les deux entrées. Code 0 et fichier de 44 octets, réduit à l’en-tête WAV. [L’analyse des arguments](apps/sandbox/src/main.rs#L269) accepte tout flottant que Rust sait lire. Exiger une durée finie et positive ou nulle, retourner le code 2 et tester l’absence de fichier en cas d’erreur. |

Ce contrôle court vérifie le démarrage, l’avancement et l’export des scènes. Il ne valide ni leur stabilité à long terme ni l’exactitude de toutes les lois physiques.

## Charge physique mesurée

### Version 309fba6 du 30 décembre, sans sondes

Deux passages successifs de `game_load`, hors éco, en 42,48 et 40,98 s. Binaire de test `66ECD9A4E4CE8932…`, release sans LTO, huit unités de génération de code. **Cinq charges sur neuf atteignent 90 % aux deux passages.** Les trois murs maçonnés et le décor manquent la cible. La révision et le profil de compilation diffèrent de ceux du 29 décembre. La variation de vitesse entre ces dates ne mesure donc pas à elle seule une régression du code.

| Scène | Médiane (ms/pas) | p95 (ms/pas) | Pire pas (ms) | Vitesse minimale |
|---|---:|---:|---:|---:|
| `macon-100-repos` | 15,03 / 15,77 | 31,9 / 32,9 | 35 / 36 | **40 / 37 %** |
| `macon-60-choc` | 14,20 / 13,79 | 20,0 / 19,6 | 22 / 25 | **50 / 46 %** |
| `macon-60-repos` | 10,09 / 10,29 | 17,4 / 21,0 | 18 / 24 | **62 / 55 %** |
| `decor-3000` | 10,89 / 9,64 | 19,2 / 16,8 | 22 / 18 | **62 / 70 %** |
| `mur-libre-48` | 2,76 / 2,68 | 3,9 / 3,8 | 5 / 5 | 100 / 100 % |
| `eboulis-50` | 2,09 / 1,98 | 2,6 / 2,6 | 5 / 7 | 100 / 100 % |
| `eboulis-100` | 3,66 / 4,02 | 5,0 / 5,6 | 6 / 11 | 100 / 100 % |
| `bloc-brise` | 0,09 / 0,09 | 0,2 / 0,2 | 5 / 5 | 100 / 100 % |
| `murs-beton-verre` | 2,67 / 2,75 | 6,0 / 6,1 | 63 / 65 | 100 / 100 % |

Les neuf empreintes de poses finales sont identiques entre passages. Le plus grand recouvrement échantillonné est de **0,59 mm**, sous le seuil de 1 mm. La hausse maximale d’énergie affichée est de **1,2 × 10⁻⁸ J**. Chaque cas respecte le [seuil relatif du test](apps/sandbox/src/scene/load.rs#L375). Ces contrôles ne prouvent pas la fidélité des matériaux ou des lois de rupture. Le cas béton-verre illustre aussi la limite de la vitesse moyennée sur 30 pas. Un pas de 65 ms peut retarder la commande du joueur malgré une vitesse affichée de 100 %.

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

Les cas « repos » commencent après [10 pas de préparation](apps/sandbox/src/scene/load.rs#L116). Le profilage prolongé distingue le démarrage, le sommeil avec recherches de cavités et le sommeil après expiration des recherches. La factorisation reste une piste pour le démarrage.

Le moteur [saute les assemblages endormis](crates/physics-structures/src/world.rs#L1636) et [garde déjà deux factorisations](crates/physics-structures/src/analysis.rs#L228) par assemblage. La clé compare bit à bit les centres et les axes [dans le repère du monde](crates/physics-structures/src/world.rs#L1748). Un petit mouvement peut invalider ce calcul même si les liaisons internes restent inchangées. Pour 100 pièces liées dans un même ensemble, la matrice dense a 600 lignes et 600 colonnes, soit 2,88 Mo de coefficients en double précision.

**Deuxième piste pour le mur.** Pendant les 60 premiers pas mesurés du mur de 100 briques, [solve_kept](crates/physics-structures/src/analysis.rs#L331) rencontre 122 défauts de cache sur 159 consultations. Assemblage et création des factorisations, éviction comprise, totalisent en moyenne 4,17 et 3,07 ms par pas lors des deux passages. À +540, aucune consultation. Sur le mur percuté, chaque départ compte 5 646 défauts sur 5 660 consultations, avec de petites matrices. Le nombre de défauts seul ne permet donc pas de classer les priorités. Si ce poste reste coûteux après les cavités, tester une formulation dans le repère local, en transformant aussi les efforts, moments et axes. Invalider lors d’une rupture ou d’un changement des liaisons actives. Comparer les efforts et l’instant de rupture sur les murs translatés et tournés et rejouer [le test de factorisation](crates/physics-structures/src/analysis.rs#L548).

### Décomposer les pas les plus longs

Le [choix du solveur](apps/sandbox/src/scene.rs#L2452) dépend de la précision, des débris et, dans la version actualisée, des cavités fermées. Dans [resolve_contacts](crates/engine-core/src/simulation.rs#L1269), un essai rapide copie les états proposés. Le [rapport des masses](crates/engine-core/src/contact/fast.rs#L222), puis le [bilan d’énergie ou le recouvrement](crates/engine-core/src/simulation.rs#L1740) peuvent faire rejouer le pas par le chemin ordinaire. Le code confirme cette possibilité. Sa fréquence pendant les pics reste inconnue.

Sur les cinq départs de la scène la plus lente, journaliser en mémoire le nombre de contacts, la taille du plus grand groupe, les tentatives rapides, le motif des refus et les durées des phases de détection, résolution, séparation et rupture. Exporter après la mesure. Si les refus dominent, chercher à rejeter plus tôt les cas déjà incompatibles ou à mutualiser une préparation identique entre les deux chemins. Sinon, optimiser la phase effectivement dominante. Préserver les contrôles d’énergie et de pénétration.

### Mesurer le coût des pièces au repos

[Scene::step](apps/sandbox/src/scene.rs#L2159) appelle [motions](apps/sandbox/src/scene/noise.rs#L28) qui reconstruit une table par corps à partir de toutes les pièces. Plusieurs pièces soudées peuvent désigner le même corps. [falls](apps/sandbox/src/scene.rs#L2557) reparcourt les pièces, puis un autre parcours recherche les pièces trop éloignées. Même sans source, [attract](apps/sandbox/src/scene/magnetism.rs#L526) cherche les aimants et [conduct](apps/sandbox/src/scene/circuit.rs#L1649) peut parcourir tous les matériaux pour rechercher une batterie.

Les sondes donnent moins de 0,18 ms par pas en moyenne pour `attract` et `electrify` réunis sur le décor. Prioriser les mouvements, les appuis et les chutes. Contrôler le réveil, les bruits d’impact et la première chute. Si les recherches de sources deviennent coûteuses à plus grande échelle, préserver les courants induits sans batterie, la mémoire du fer et le nettoyage du dernier champ actif.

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

**Étendre la couverture.** Les [neuf charges](apps/sandbox/src/scene/load.rs#L38) testent principalement les solides. Ajouter les démarrages de Bobine, Roue, Mou et Eau, puis une cuve qui se ferme et s’ouvre. Publier séparément le démarrage et le régime établi. Pour les systèmes alimentés, suivre l’énergie injectée et les pertes. Le plafond de création d’énergie d’une scène passive ne s’applique pas directement à un circuit sur batterie ou à une chaudière.

**Rendre les séries comparables.** Sur 60 valeurs, [game_load](apps/sandbox/src/scene/load.rs#L364) prend les 31ᵉ et 58ᵉ valeurs pour médiane et p95, contre les 30ᵉ et 57ᵉ dans [Stats](benchmarks/src/stats.rs#L16). Documenter ou unifier les rangs. Le [programme de mesure](benchmarks/src/main.rs#L181) conserve la première série et compare les résultats physiques des répétitions. Pour l’étude de la dispersion, enregistrer les durées de chaque répétition.

| Point vérifiable dans le code | Conséquence | Correction proposée |
|---|---|---|
| [circuit_cost](apps/sandbox/src/scene/circuit.rs#L2540) appelle `electrify` puis [Scene::step](apps/sandbox/src/scene.rs#L2159), qui appelle aussi `electrify`. [magnet_cost](apps/sandbox/src/scene/magnetism.rs#L2197) fait de même avec `attract` et `electrify`. | Les états peuvent évoluer deux fois. Le premier chronomètre le tout, le second mesure uniquement les appels supplémentaires. Les résultats ne représentent pas un pas normal. | Instrumenter les appels à leur emplacement réel sous configuration de test. Vérifier sur 240 pas que les positions, courants et charges finales restent identiques avec et sans chronométrage. |
| [Graphics::draw](apps/sandbox/src/app.rs#L228) peut sortir sans présenter l’image. [Le compteur](apps/sandbox/src/app.rs#L1786) avance quand même. Le titre compte quant à lui des mises à jour et [sa minuterie](apps/sandbox/src/app.rs#L1052) inclut le temps passé au menu. | `--frames` peut surestimer les présentations. La première valeur après une longue pause au menu peut être trop faible. | Compter les appels à `present` aboutis, signaler séparément les acquisitions manquées et réinitialiser la fenêtre de mesure en quittant le menu. Tester une réduction et une restauration de fenêtre. |
| [game_load](apps/sandbox/src/scene/load.rs#L294) vérifie le recouvrement tous les dix pas et affiche les échecs de vitesse sans faire échouer le test. | Un pic transitoire peut passer inaperçu et un test vert peut masquer un jeu ralenti. | Garder le suivi de performance séparé des assertions physiques. Rejouer les cas critiques avec contrôle à chaque pas hors chronométrage. |

## Mémoire et robustesse

- **Relectures du laboratoire.** [Scene::picture](apps/sandbox/src/scene.rs#L2413) stocke la pose de chaque pièce, même fixe, [60 fois par seconde simulée](apps/sandbox/src/replay.rs#L19). Pour 1 000 pièces pendant 10 minutes, cela représente 36 millions de poses, soit au moins 1,296 Go pour les seuls champs (identifiant de 8 octets et 7 flottants de 4 octets). C’est une estimation hors alignement, image initiale et maillages. Tester des images clés avec stockage des seules poses modifiées entre elles. Vérifier les sauts arrière, les fractures, la lecture des anciens fichiers et l’identité des poses reconstruites.

- **Dessins sur mesure.** [Outline::made](apps/sandbox/src/outline.rs#L437) déduplique les plans par recherche linéaire et conserve chaque plan distinct avec `Box::leak` dans une table statique. C’est un choix explicite pour conserver `Copy`. La mémoire reste retenue jusqu’à la fermeture du processus, y compris si le joueur change de scène. Mesurer les octets retenus et le temps de validation après 1 000 plans distincts, puis après réouverture des mêmes plans. Si nécessaire, remplacer les références permanentes par des identifiants liés à un registre dont la durée de vie couvre aussi l’inventaire et les relectures.
- **Exports audio.** [record et save](apps/sandbox/src/sound.rs#L624) gardent toute la piste stéréo en `f32`, puis construisent un second tampon PCM. À 48 kHz, dix minutes demandent environ 346 Mo décimaux pour ces deux seuls tampons. Écrire le PCM par blocs, vérifier la capacité du format WAV et rejeter en amont les durées négatives, non finies ou hors limites. Comparer l’export octet par octet sur les chocs à cheval entre deux blocs.

## Reproduire les essais

### Vérifications du 30 décembre sur les sources du dépôt

La compilation sans sondes réutilise le dossier de construction temporaire. L’option `--offline` suppose que les dépendances sont disponibles en local. Les commandes ci-dessous reproduisent les contrôles avec le même profil. Les tests longs et graphiques ont été lancés directement via les exécutables de test produits par Cargo. Les six contrôles en scène et le test des rails sont déjà compris dans la suite générale.

```powershell
$profil = @('--release', '--locked', '--offline', '--config', 'profile.release.lto=false', '--config', 'profile.release.codegen-units=8', '-j', '4', '--target-dir', 'target/audit-perfs/target')
cargo test @profil --workspace --no-fail-fast
cargo test @profil -p sandbox a_current_pushes_the_bar_along_the_rails -- --nocapture
cargo test @profil -p sandbox -- a_sealed_chest_gains_pressure_with_heat heated_air_lifts_a_piston_at_constant_pressure wood_floats_in_a_closed_tank_and_steel_stays_down things_float_or_sink_in_the_tank a_current_turns_the_wheel a_coil_magnetises_iron --nocapture --test-threads=1
cargo test @profil -p physics-fluids --test bodies a_dropped_sphere_oscillates_as_measured -- --exact --ignored --nocapture
```

Pour les exports CSV, utiliser la dernière ligne pour la chute, le projectile et le ressort. Pour le rebond, retenir le maximum de `z_m` après 0,45 s et jusqu’à 1,1 s. Les décimales des arguments utilisent le point.

```powershell
$cli = '.\target\audit-perfs\target\release\simulation-cli.exe'
foreach ($h in '0.02','0.01','0.005','0.008333333333333333') {
    foreach ($m in 'semi-implicit','verlet') {
        & $cli free-fall --dt $h --steps ([int](2/[double]$h)) --integrator $m | Select-Object -Last 1
    }
}
& $cli free-fall --dt 0.01 --steps 200 --mass 3 --integrator semi-implicit | Select-Object -Last 1
& $cli projectile --dt 0.01 --steps 100 --integrator semi-implicit | Select-Object -Last 1
foreach ($h in '0.01','0.005','0.0025') {
    & $cli oscillator --dt $h --steps ([int](0.25/[double]$h)) --integrator semi-implicit | Select-Object -Last 1
}
foreach ($h in '0.008333333333333333','0.001','0.0001') {
    & $cli bounce --dt $h --steps ([int](1.1/[double]$h)) --integrator verlet |
        ConvertFrom-Csv | Where-Object { [double]$_.time_s -gt 0.45 } |
        ForEach-Object { [double]$_.z_m } | Measure-Object -Maximum
}
```

Pour Bobine, l’exécutable sans sondes du 30 décembre porte le préfixe SHA-256 `EA702B3EA9E07C63`. Lancer chaque commande dans un processus neuf et mesurer le temps écoulé jusqu’à sa fermeture. La charge utilise le même profil, avec `ECO=0` et sans filtre de scène.

```powershell
cargo build @profil -p sandbox
$jeu = '.\target\audit-perfs\target\release\sandbox.exe'
foreach ($d in '0','0.25','2','2','0.25','0') {
    $t = [Diagnostics.Stopwatch]::StartNew()
    & $jeu bobine --seconds $d --son "target/audit-perfs/bobine-$d.wav"
    if ($LASTEXITCODE -ne 0) { throw 'Échec de Bobine' }
    "$d s en $($t.ElapsedMilliseconds) ms"
}
$env:ECO = '0'
$env:JEU = ''
cargo test @profil -p sandbox scene::load::game_load -- --exact --ignored --nocapture
```

### Profilage antérieur du 29 décembre

Pour le diagnostic isolé, le manifeste utilisé était `target/audit-perfs/Cargo.toml`, avec `--release --locked --offline --config profile.release.lto=false --config profile.release.codegen-units=8 -j 4`. La copie a servi aux commandes `cargo build -p benchmarks` et `cargo test -p sandbox --no-run` avec ces options. Les sondes ne sont pas actives dans les sources du jeu. Le premier binaire contenait les compteurs généraux, le suivant les compteurs détaillés supplémentaires. Leurs préfixes SHA-256 sont respectivement `C680AA50DC0322B3` et `E1D4B2302BF1BD68`.

- Sur la copie instrumentée, exécuter séparément `scene::load::profile_spage`, `scene::load::profile_chamber` et `scene::load::profile_electric` avec `--exact --ignored --nocapture`, deux fois chacun. Les compteurs sont globaux. Une seule mesure doit tourner à la fois. Les essais ciblés gardent leurs propres fenêtres et ne reconstruisent pas la vue tous les deux pas.
- Les filtres `ordinary_display_cost` et `live_light_cost` avec `--ignored --nocapture` existent aussi sans sondes. Le premier écarte dix images sur soixante. Le second inclut les soixante images.
- Pour chaque valeur de `N` dans 1, 8, 8, 1, exécuter `benchmarks.exe ef-24576 mou-192 tas-60 sommeil-1000 --fils N --graine 7`. Consigner les quatre sorties séparément.

### Lancement en fenêtre, contrôles et exports du 29 décembre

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
