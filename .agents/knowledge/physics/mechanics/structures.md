# Structures : fixations, efforts et rupture

**Objectif.** Qu'une construction tienne ou casse selon les efforts, les matières et les fixations.

## Modèle

1. Les pièces fixées forment **un seul corps rigide**, recréé à chaque pose, retrait ou rupture avec sa quantité de mouvement et son moment cinétique. Un corps ancré est fixe.
2. À chaque pas, chaque pièce reçoit son poids, ses forces de contact et, dans un corps libre, `-m a` et le moment d'inertie correspondant (principe de d'Alembert, `a` étant déduite de ces mêmes charges).
3. Les efforts des liaisons sont obtenus par la **méthode des raideurs** : pièces rigides à six petits déplacements, liaisons de raideur proportionnelle à leur section. Au sol, une pièce non ancrée a un appui qui pousse sans retenir.
4. Une liaison cède quand son taux de travail dépasse 1.

## Casse dans une pièce (méthode des coupes)

À la création, des plans de coupe sont préparés perpendiculairement aux trois axes de la pièce (aux huitièmes, chaque morceau gardant au moins 5 cm). À chaque pas, tout ce qui agit d'un côté d'un plan donne les efforts `N, V, M, T` dans la section :

- poids et inertie du morceau, `m (g - a)` et `-I α` ;
- appuis, répartis sur leur étendue, un appui distinct par face et par objet touché ;
- efforts des fixations, répartis sur leur section.

Le taux de travail est celui des formules ci-dessous, avec la **résistance du matériau** et une section rectangulaire de même aire que la coupe. Quand il dépasse le **seuil d'énergie** (ci-après, 1 pour une grande pièce), la pièce **se fend sur ce plan** en deux morceaux (davantage pour le verre trempé) qui conservent masse et mouvement ; les fixations suivent le morceau qui les contient. Une section posée à plat sur le sol de part et d'autre ne fléchit pas.

**Confirmation sur le pas courant.** Les appuis sont lissés pour ne pas casser sur un tremblement du solveur, mais ce lissage retient quelques pas des forces disparues, et les replace là où la face touche maintenant : un gravat qui n'était plus pincé se fendait sous son propre poids. Une coupe n'est donc dépassée que si les appuis lissés **et** les contacts du seul pas courant la dépassent (le plus faible des deux taux, coupe par coupe ; les chocs comptent dans les deux). Choix propre au projet. Les liaisons n'ont pas cette confirmation.

### Pièce serrée entre deux faces

Le solveur ne garde que quelques points d'appui par face, différents d'une face à l'autre. Dans une pile immobile, ils tordaient (2 à 37 MPa) des plaques qui touchent leurs voisines partout, et chaque casse en préparait d'autres. Une coupe dépassée est donc rejugée quand la matière est **appuyée à plat sur deux faces opposées** de la pièce :

- appui à plat : face contre face, inclinaison d'au plus `2 %` (tolérance du solveur pour reconnaître une face), ou sol rigide perpendiculaire à la gravité ;
- les appuis d'une même face comptent **ensemble** (une plaque tenue par une mosaïque de gravats) et en couvrent au moins `70 %` : pour une coupe en travers, de toute la face ; pour une coupe en long, de la bande large de l'épaisseur `e` de part et d'autre du plan, mesurée sur une grille de 16 × 16 points. Une dalle entre deux murs n'est donc pas concernée ; un vide plus étroit que `0,6 e` au droit de la coupe est ignoré.

Soit `N` la poussée qui serre, `T` les poussées de côté (résultante de chaque face serrée, et chaque autre force séparément) et `l` la plus petite largeur :

```text
T e / N <= l / 6 et T <= 0,5 N   ni flexion, ni cisaillement, ni torsion : les appuis, déplacés
                                 dans le tiers central, équilibrent T sans traction
sinon                            flexion et torsion <= T/2 × (e, plus la largeur autour de
                                 l'axe serré) ; cisaillement <= T
```

La compression ou la traction de la section n'est jamais réduite. Pour une coupe en long, le frottement des deux faces se compense sur place : il ne compte que pour `1,5 e / l`. Limites : une torsion réelle entre deux faces qui pivotent est ignorée ; la face d'une pièce ronde est comptée comme son rectangle englobant ; les morceaux d'un objet percé sont exclus. Le tiers central est un résultat classique de la résistance des matériaux, repris sans source consultée ; la règle et ses seuils sont propres au projet. **Module** : `bearing.rs`.

### Casse précise et adaptative

Aux crans 4 et 5 de précision, des plans **fins** s'ajoutent aux plans ordinaires :

| Cran | Positions par direction | Plus mince morceau | Directions |
| --- | --- | --- | --- |
| 1 à 3 | 8 | 5 cm | les 3 axes de la pièce |
| 4 | 16 | 3 cm | les 3 axes |
| 5 | 16 | 2 cm | les 3 axes et 6 plans à 45° entre deux axes |

Un plan fin n'est gardé que si chacun des deux morceaux a au moins le volume d'un cube du plus mince autorisé, pour ne pas détacher des éclats d'un coin. Les plans fins ne sont préparés que pour une pièce **sollicitée** (un plan ordinaire au-delà de la moitié de son seuil) ou trop petite pour en avoir d'ordinaires, puis conservés. C'est une heuristique : un plan en biais pourrait dépasser son seuil alors que tous les plans ordinaires restent sous la moitié du leur. Le calcul des efforts, le seuil d'énergie et la section rectangulaire équivalente sont ceux des plans ordinaires. Valeurs et seuils propres au projet.

## Casse moins fine (mode éco)

**Approximation**, désactivée par défaut (`Structures::set_fragments(Some(N))`, 25 décembre 2026) : pour une pièce **détachée** (seule dans son corps, non ancrée), une coupe qui donnerait un morceau plus léger que la masse de l'objet posé divisée par `N` est ignorée. Un objet libre donne donc au plus `N` morceaux, quelle que soit sa taille, et aucun objet n'est incassable. Ce qui tient encore à une autre pièce ou au sol casse **sans limite** : c'est ce qui décide de l'effondrement. Étendue à toutes les pièces, la limite laissait un côté perché (16 à 18 % de la masse à 4 s) dans un départ sur six. Le bac à sable prend `N = 16`, en mode éco et à partir de 60 pièces éveillées.

Ce qui est négligé : les gravats sont plus gros et moins nombreux, un bloc détaché trop petit pour être coupé reste entier même surchargé, et sa contrainte affichée ignore les coupes interdites. Une matière qui éclate garde ses 32 éclats. Chaque morceau d'un objet **percé** compte pour un objet.

Immeuble de `building_collapse`, mode éco, 6 départs, moyenne ± écart type entre départs :

| | 2 s, sans | 2 s, `N = 16` | 4 s, sans | 4 s, `N = 16` |
| --- | --- | --- | --- | --- |
| Pièces | 512 ± 125 | 180 ± 15 | 849 ± 256 | 274 ± 20 |
| Hauteur moyenne de la masse (m) | 2,68 ± 0,64 | 2,88 ± 0,35 | 1,50 ± 1,00 | 0,86 ± 0,35 |
| Rayon contenant 90 % de la masse (m) | 3,73 ± 0,22 | 3,81 ± 0,44 | 5,07 ± 0,44 | 5,45 ± 0,50 |
| Énergie dissipée (kJ) | 1659 ± 476 | 1479 ± 316 | 2920 ± 870 | 3459 ± 350 |
| Calcul de la dernière demi-seconde (s) | 10,8 | 6,4 | 14,8 | 8,3 |

L'écart avec et sans reste sous la dispersion entre départs ; à 1 s, l'immeuble est un peu plus haut (4,30 ± 0,22 m contre 4,12 ± 0,20). Six départs n'excluent pas un petit retard. Quatre calculs tournaient à la fois : seuls les rapports de temps comptent. `N` et le seuil de 60 pièces sont des choix du projet, sans source consultée.

## Énergie d'une fissure

Dépasser la résistance ne suffit pas : il faut aussi de quoi créer la nouvelle surface (critère de Griffith). Sans cela, les morceaux se refendaient à toutes les tailles.

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `K` | Ténacité `K_Ic` | Pa·√m |
| `E` | Module de Young | Pa |
| `G = K²/E` | Énergie par unité de surface fissurée (contrainte plane) | J/m² |
| `V` | Volume de la pièce | m³ |
| `A` | Aire de la coupe | m² |
| `l = (K/f_t)²` | Longueur caractéristique | m |

```text
énergie élastique emmagasinée   U = σ² V / (6 E)      (flexion uniforme)
condition                       U ≥ G A
avec σ = u f_t                  u ≥ √(6 l A / V)
seuil de rupture                max(1, √(6 l A / V))
```

`V/A` est la longueur de la pièce en travers de la coupe. Le seuil dépasse 1 sous `6 l` : environ `0,49 m` pour le béton, `1,4 m` pour le calcaire, `26 cm` pour le granite, `9 cm` pour le pin et l'acier. **Les petits morceaux résistent donc davantage**, dans le sens de l'effet d'échelle.

Ténacités lues : béton `0,2 à 1,4` (milieu retenu), acier `50` (nuance 4340), aluminium `14 à 28`, alliage de titane `84 à 107` MPa·√m. Verres et minéraux : verre sodocalcique `0,75` (interpolée dans la source), quartz et améthyste `1,5 ± 0,3`, grenat almandin-pyrope `1,4 ± 0,3`, rubis et saphir `2,38` (plan le plus faible, `2,38` à `4,54` selon le plan), diamant naturel `2,0`, topaze `1,04 ± 0,10` (indentation sur {001}), fluorite `0,51` (plan de clivage {111}, double poutre ; `0,89 ± 0,13` par indentation), calcite `0,2` (plan de clivage {10-11}, `0,18 à 0,22` ; `0,39 ± 0,12` par indentation), émeraude `0,196` (béryl, plan {10-10} ; `0,248` sur {11-20}, plan basal non mesuré). Pour la fluorite et la calcite, la valeur du plan de clivage est retenue puisque les coupes suivent ces plans. La valeur du béryl paraît basse face à la topaze, qui se clive pourtant mieux : les indentations d'études différentes se comparent mal. **Toutes les autres sont estimées** : autres verres `0,75`, autres minéraux `1` (bas de l'intervalle `1` à `1,8` mesuré sur des silicates), pierres et brique `1`, bois en travers du fil `5`, alliages d'aluminium `27`, autres alliages `40`, autres métaux `30`.

Limites : la répartition réelle de la contrainte n'est pas toujours une flexion uniforme (le facteur `6` varie) ; l'énergie n'est pas retirée du mouvement, la découpe n'en créant pas ; les métaux très mous (plomb, étain) deviennent presque incassables faute de modèle de pliage.

## Matière continue : objets creux et percés

La méthode des coupes demande des pièces **convexes**. Un objet creux ou percé est donc fait de plusieurs morceaux convexes, liés par une fixation propre, la **matière** (`Fixing::Whole`) :

- **Résistance** : celle du matériau. Le seuil d'énergie `max(1, √(6 l A / V))` s'applique, `V` étant le volume des deux morceaux liés.
- **Perçage** (`Structures::carve`) : différence exacte entre polyèdres convexes. Les morceaux se touchent face contre face ; la section d'une liaison est la partie commune des deux faces. La masse retirée est celle du volume percé. Les autres fixations sont partagées entre les morceaux qu'elles touchent encore.
- **Section entière** : les morceaux n'existent que pour le calcul. Quand une coupe d'un morceau dépasse son seuil, elle est vérifiée sur tous les morceaux que le plan coupe **et** que la matière relie dans ce plan. Forces et moments sont sommés au centre commun :

```text
A = Σ Aᵢ        c = Σ Aᵢ cᵢ / A
F = Σ Fᵢ        M = Σ (Mᵢ + (cᵢ - c) × Fᵢ)
I = Σ (Iᵢ + Aᵢ dᵢ²)        dᵢ : distance de cᵢ à l'axe passant par c
```

  La pièce ne se fend que si ce taux dépasse aussi 1. Sans cela, une tranche de 3 mm laissée entre deux trous était calculée comme une lame isolée (jusqu'à 240 fois sa limite). `Aᵢ` et `Iᵢ` sont ceux du rectangle équivalent de chaque morceau. Deux bandes séparées par un trou ne sont pas réunies.

Limites : **pas de concentration de contrainte** au bord d'un trou ni dans un angle rentrant (une théorie élastique donne 3 fois la contrainte moyenne au bord d'un trou rond dans une plaque tendue, Kirsch 1898, cité de mémoire) ; les morceaux autour d'un trou forment une **boucle**, donc la répartition des efforts est approchée ; un trou rond a 8 côtés ; une pellicule de moins de `1 mm` part avec le trou ; `64` morceaux au plus par objet ; une sphère ne se perce pas.

Vérifié par `tests/carving.rs` : volume et masse après perçage, poutre en deux moitiés qui porte comme une poutre d'un bloc puis cède une fois percée, tranches minces qui ne se fissurent pas seules.

## Taux de travail d'une section rectangulaire

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `b`, `h` | Côtés de la section | m |
| `A = b h` | Aire | m² |
| `N` | Effort normal, positif en traction | N |
| `V` | Effort tranchant | N |
| `M_b`, `M_h` | Moments de flexion | N·m |
| `T` | Torsion | N·m |
| `f_t`, `f_c`, `f_s` | Résistances en traction, compression, cisaillement | Pa |

```text
σ_f = 6 |M_b| / (b h²) + 6 |M_h| / (h b²)
traction     N/A + σ_f   ≤ f_t
compression -N/A + σ_f   ≤ f_c
cisaillement 1,5 V/A + |T| / (0,208 a² c)  ≤ f_s     (a : petit côté, c : grand)
```

## Matériaux

| Données | Source | Réserve |
| --- | --- | --- |
| Pin : compression, cisaillement | Engineering ToolBox, bois | traction : Wikipédia (40 MPa, fil du bois) ; le bois est traité comme isotrope |
| Granite, calcaire, grès, marbre, ardoise | Engineering ToolBox, pierres | valeurs moyennes, très variables |
| Béton, brique | Engineering ToolBox | cisaillement estimé |
| Aciers, fonte, laiton, cupronickel, aluminiums | Wikipédia, résistance à la traction | compression prise égale à la traction ; cisaillement par les rapports de Wikipédia (aciers 0,75, fonte 1,3, aluminium 0,65, sinon 0,6) |
| Densités des métaux | Wikipédia, densités des éléments | |
| Fer, cuivre, aluminium, nickel, zinc, plomb, étain, argent, or, titane, tantale, tungstène, béryllium | Wikipédia, métaux recuits | |
| **Tous les autres métaux, chêne, bronze, alliage de titane** | — | **résistance estimée** (50 MPa pour les métaux), signalée à l'écran |

### Verres et minéraux

Matières fragiles : **toutes sont marquées estimées**, car au mieux la traction `f_t` vient d'une source (et la compression pour la silice fondue). Le reste suit une règle : `f_c = 8 f_t` (critère de Griffith en compression) et `f_s = f_t` (rupture à la contrainte principale maximale, égale à la cission en cisaillement pur). Ces deux règles sont classiques mais **appliquées sans source consultée**.

| Matière | `ρ` (kg/m³) | `f_t` (MPa) | Origine de `f_t` |
| --- | --- | --- | --- |
| Verre (sodocalcique, recuit) | 2530 | 41 | Wikipédia, résistance à la traction |
| Verre trempé | 2530 | 164 | « environ quatre fois plus résistant » que le recuit (Wikipédia) |
| Borosilicate | 2230 | 25 | flexion, surface abrasée (Schott, DIN 52292) ; environ 150 pour une surface intacte |
| Silice fondue | 2203 | 48,3 | Wikipédia ; compression 1100 (Wikipédia et Tydex) au lieu de la règle |
| Obsidienne | 2400 | 35 | flexion biaxiale de l'obsidienne noire, `35 ± 6,7` (Husien 2010) ; 57 à 260 selon la variété et le polissage |
| Quartz, améthyste | 2650 | 41 | module de rupture du quartz synthétique : 41 (OptoCity) ou 80 (Tydex), le plus bas retenu |
| Rubis, saphir | 4010, 4020 | 300 | limite élastique apparente du saphir (Crystran) ; Wikipédia donne 400 à 1900 |
| Émeraude, topaze, grenat | 2760, 3530, 4050 | 41 | **estimée**, comme le quartz : aucune mesure sur monocristal trouvée, après deux recherches |
| Diamant | 3520 | 1600 | plus basse des deux valeurs de Wikipédia (1600 et 2800) |
| Fluorite, calcite, sel gemme | 3180, 2710, 2170 | 36,54 ; 4,83 ; 3,9 | limites élastiques apparentes (Crystran) |

Densités : Wikipédia (milieu de l'intervalle pour le rubis, le saphir et la topaze ; almandin pour le grenat), Crystran pour la fluorite, la calcite et le sel.

**Clivage.** Les cristaux à clivage parfait dans au moins trois directions ne se fendent que sur ces plans, à la place des plans ordinaires :

| Cristal | Plans | Normales |
| --- | --- | --- |
| Sel gemme | cubique {001} | les 3 axes de la pièce |
| Diamant, fluorite | octaédrique {111} | `(±1, ±1, 1)/√3`, 4 directions |
| Calcite | rhomboédrique | 3 directions à 74° 55' l'une de l'autre, à égale distance de `z` |

Les axes du cristal sont ceux de la pièce (hypothèse), et les morceaux les gardent. Le plan cède selon le taux de travail habituel, calculé sur sa section inclinée : sous une traction `σ` à l'angle `θ` de la normale, la contrainte normale est `σ cos²θ` et la cission moyenne `σ sinθ cosθ`. C'est la contrainte normale critique de la loi de Sohncke, à laquelle s'ajoute ici la limite en cisaillement ; Bradt (1997) lui préfère un critère de ténacité, que le seuil d'énergie ne reprend qu'en partie. Une poutre de fluorite ou de diamant résiste donc mieux en flexion que `f_t` seul ne le dirait (`cos²θ = 1/3`). Le quartz, le corindon et le grenat n'ont pas de clivage net. La topaze (un seul plan parfait, {001}) et l'émeraude (un plan imparfait) gardent les plans ordinaires, dont celui-là fait partie, **sans qu'il soit plus faible** : la ténacité de la topaze n'est connue que sur {001}, celle du béryl que sur deux plans prismatiques, donc aucun rapport entre le plan de clivage et un autre.

**Verre trempé.** À la première fissure, la pièce entière éclate en 32 éclats au plus (chacun d'au moins 2 cm d'épaisseur), par partages successifs du plus gros morceau en travers de sa longueur. Les éclats sont en verre ordinaire, la trempe étant perdue, et les fixations de la pièce cèdent. Nombre et taille sont un compromis de coût propre au projet : un vrai vitrage donne des milliers de morceaux de la taille d'un ongle. L'énergie des contraintes internes n'est pas libérée en mouvement.

**Affichage.** Opacité par matière, choisie à l'œil : ni réfraction, ni reflet, ni absorption selon l'épaisseur.

Limites propres : hors clivage, cristaux traités comme **isotropes** ; section inclinée assimilée à un rectangle de même aire, donc flexion approchée sur un plan de clivage (erreur non mesurée) ; résistance d'un petit échantillon appliquée à des blocs de toute taille, alors qu'elle baisse avec les défauts. Fixations : posé ou collé seulement (choix du projet : pas de scellement ni de monture).

Mercure, francium et astate sont absents (liquide ou données incertaines). Gallium et césium fondent près de la température ambiante : l'effet de la température n'existe pas encore. Les densités des pierres autres que le marbre et le béton sont des valeurs usuelles non sourcées.

## Fixations (résistances traction / cisaillement)

| Fixation | Valeur | Origine |
| --- | --- | --- |
| Matière | résistance du matériau | objets creux ou percés, voir plus haut ; ne se choisit pas à la pose |
| Colle | 0,7 / 0,7 MPa | seuil minimal cité pour un adhésif ; les colles courantes sont plus fortes |
| Clous ou vis | 0,5 / 1,0 MPa | **estimation** |
| Boulons | 8 / 4,8 MPa | boulons 8.8 (800 MPa) occupant **1 % de la section** (hypothèse) ; cisaillement 0,6 |
| Mortier | 0,2 / 0,1 MPa ; compression 12,4 | Eurocode 6, annexe nationale chypriote, lue en résumé ; mortier type S |
| Ciment | 2,8 / 2,8 MPa | traction du ciment Portland ; cisaillement estimé |
| Soudure | 410 / 246 MPa | métal d'apport E60 |
| Ancrage au sol | 0,1 / 0,1 MPa ; compression 1 | **estimation** |

Chaque liaison est limitée par le plus faible des matériaux joints.

## Hypothèses et limites

- **Pas une règle de construction réelle** : valeurs indicatives, sans coefficient de sécurité, fatigue, concentration de contraintes ni flambement.
- Cassures **planes**, perpendiculaires aux axes de la pièce (ou à 45° au cran 5), une par pas et par pièce : pas d'autres obliques, de fissures courbes, d'éclats ni de plasticité (un métal ductile casse comme une pierre, au lieu de plier).
- Les sphères ne se fendent pas. L'écrasement local sous un contact n'est pas calculé.
- **Aucune déformation** : ni élastique, ni permanente. Pas de propagation d'onde de choc, de vitesse de déformation ni de défauts aléatoires.
- Une section non rectangulaire (cylindre, prisme) est approchée.
- Le nombre de pièces n'est pas limité ; une coupe laisse au moins `5 cm` d'épaisseur de chaque côté, ce qui borne la fragmentation d'une pièce.
- Efforts exacts pour une structure en arbre ; avec des boucles ou plusieurs appuis, répartition approchée.
- Force d'un choc = impulsion divisée par **10 ms** (hypothèse) ; forces d'appui lissées sur quelques pas.
- Section d'un contact : recouvrement des faces, mesuré par un rectangle. Arête contre arête : pas de liaison. Contact ponctuel : section de 1 cm².
- Un corps libre fait de plusieurs pièces n'a pas de calcul d'efforts pour ses appuis au sol autre que les contacts du moteur.
- Coût mesuré (réglages du jeu, 27–28 novembre 2026) : `1 ms` par pas pour 20 pièces liées, `3 ms` pour 40, `8 ms` pour 80.

**Module** — `crates/physics-structures` (`fracture.rs` pour la méthode des coupes, `carve.rs` pour le perçage). Implémenté.

## Sources

Consultées le 28 novembre 2026.

- [Engineering ToolBox — compression et traction](https://www.engineeringtoolbox.com/compression-tension-strength-d_1352.html), [pierres](https://www.engineeringtoolbox.com/stone-masonry-strength-d_1833.html), [bois](https://www.engineeringtoolbox.com/timber-mechanical-properties-d_1789.html).
- Wikipédia : [résistance à la traction](https://en.wikipedia.org/wiki/Ultimate_tensile_strength), [densités des éléments](https://en.wikipedia.org/wiki/Densities_of_the_elements_(data_page)), [cisaillement](https://en.wikipedia.org/wiki/Shear_strength), [boulons et vis](https://en.wikipedia.org/wiki/Screw#Mechanical_classifications), [mortier](https://en.wikipedia.org/wiki/Mortar_(masonry)), [soudage à l'électrode](https://en.wikipedia.org/wiki/Shielded_metal_arc_welding), [colle à bois](https://en.wikipedia.org/wiki/Wood_glue).
- Verres et minéraux, consultées le 24 décembre 2026 : Whitney, Broz et Cook (2007), [*Hardness, toughness, and modulus of some common metamorphic minerals*](https://robertfcook.org/wp-content/uploads/2023/06/whitney_p281-288_07-1.pdf), American Mineralogist 92, 281-288, tableau 1 (quartz, grenat) ; NIST, [ténacité du saphir](https://srdata.nist.gov/CeramicDataPortal/Tough/Ftgsaph) (Iwasa et Ueno 1981, repris de seconde main) ; Crystran, [saphir](https://www.crystran.com/optical-materials/sapphire-al2o3), [fluorite](https://www.crystran.com/optical-materials/calcium-fluoride-caf2), [calcite](https://www.crystran.com/optical-materials/calcite-caco3), [sel](https://www.crystran.com/optical-materials/sodium-chloride-nacl) ; Wikipédia : [diamant](https://en.wikipedia.org/wiki/Material_properties_of_diamond), [silice fondue](https://en.wikipedia.org/wiki/Fused_quartz), [verre trempé](https://en.wikipedia.org/wiki/Tempered_glass), [verre sodocalcique](https://en.wikipedia.org/wiki/Soda%E2%80%93lime_glass), [borosilicate](https://en.wikipedia.org/wiki/Borosilicate_glass) et l'article de chaque minéral ; [clivage](https://en.wikipedia.org/wiki/Cleavage_(crystal)) ; quartz : [Tydex](https://www.tydexoptics.com/materials1/for_transmission_optics/crystal_quartz/), [OptoCity](http://www.optocity.com/Quartz.htm) ; silice : [Tydex](https://www.tydexoptics.com/materials1/for_transmission_optics/fused_silica/) ; Bradt (1997), [*Cleavage of ceramic and mineral single crystals*](https://www.osti.gov/biblio/293153-cleavage-ceramic-mineral-single-crystals), résumé seulement. Loi de Sohncke : énoncé vu dans un résumé de recherche ([Nature, 1956](https://www.nature.com/articles/178536a0)), article **non ouvert** (accès refusé). Borosilicate : Schott, [fiche BOROFLOAT 33](https://www.edmundoptics.com/ViewDocument/schott-borofloat-technical-data-sheet-english.pdf) et [fiche mécanique](https://media.schott.com/api/public/content/fc404ab40c984d77a2a3d2a19d2b86d7) ; fluorite : NIST, [ténacité de CaF2](https://srdata.nist.gov/CeramicDataPortal/Tough/Ftgcaf2). Valeurs relevées par une recherche de l'utilisateur, **documents non ouverts ici** (accès refusé ou non trouvés) : Broz, Cook et Whitney (2006), [*Microhardness, toughness, and modulus of Mohs scale minerals*](https://doi.org/10.2138/am.2006.1844), American Mineralogist 91, 135-142, tableau 3 (topaze ; indentations de la fluorite et de la calcite) — un [résumé de 2004](https://gsa.confex.com/gsa/2004AM/webprogram/Paper78553.html) des mêmes travaux, lui ouvert, donnait 1,4 à 1,5 pour la topaze ; Schultz, Jensen et Bradt (1994), [*Single crystal cleavage of brittle materials*](https://doi.org/10.1007/BF00012370), International Journal of Fracture 65, 291-312 (calcite {10-11}) ; Adewoye (1986) (béryl) ; Husien (2010), [*Fracture Behavior and Mechanical Characterization of Obsidian*](https://shareok.org/handle/11244/9947), Oklahoma State University ; Pereira et al. (2026) (obsidiennes du Mexique).
- [Annexe nationale chypriote de l'EN 1996-1-1](https://moi.gov.cy/MOI/moiup/moi.nsf/All/05FE06BB537676ACC22585A100430DF8/$file/Cyprus_National_Annex_To_CYS_EN_1996-1-1_2005A1_2012_.pdf), non lue directement.

- Wikipédia : [ténacité](https://en.wikipedia.org/wiki/Fracture_toughness) (tableau des `K_Ic`), [mécanique de la rupture](https://en.wikipedia.org/wiki/Fracture_mechanics) (`G = K²/E` en contrainte plane).

La condition d'énergie combine ces relations avec l'énergie élastique d'une poutre, appliquée sans source consultée ; ce n'est pas un modèle publié tel quel.

Découpe de polygones pour la section commune : Sutherland et Hodgman (1974), *Reentrant polygon clipping*, **cité de mémoire, non consulté**.

La méthode des raideurs et les formules de section sont des résultats classiques de résistance des matériaux, appliqués sans source consultée et vérifiés par des cas de statique.
