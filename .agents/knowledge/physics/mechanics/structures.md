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

Le taux de travail est celui des formules ci-dessous, avec la **résistance du matériau** et une section rectangulaire de même aire que la coupe. Au-delà de 1, la pièce **se fend sur ce plan** en deux morceaux qui conservent masse et mouvement ; les fixations suivent le morceau qui les contient. Une section posée à plat sur le sol de part et d'autre ne fléchit pas.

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

Mercure, francium et astate sont absents (liquide ou données incertaines). Gallium et césium fondent près de la température ambiante : l'effet de la température n'existe pas encore. Les densités des pierres autres que le marbre et le béton sont des valeurs usuelles non sourcées.

## Fixations (résistances traction / cisaillement)

| Fixation | Valeur | Origine |
| --- | --- | --- |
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
- Cassures **planes**, perpendiculaires aux axes de la pièce, une par pas et par pièce : pas de fissures obliques, d'éclats ni de plasticité (un métal ductile casse comme une pierre, au lieu de plier).
- Les sphères ne se fendent pas. L'écrasement local sous un contact n'est pas calculé.
- Une section non rectangulaire (cylindre, prisme) est approchée.
- Au plus 160 pièces peuvent exister par fragmentation.
- Efforts exacts pour une structure en arbre ; avec des boucles ou plusieurs appuis, répartition approchée.
- Force d'un choc = impulsion divisée par **10 ms** (hypothèse) ; forces d'appui lissées sur quelques pas.
- Section d'un contact : recouvrement des faces, mesuré par un rectangle. Arête contre arête : pas de liaison. Contact ponctuel : section de 1 cm².
- Un corps libre fait de plusieurs pièces n'a pas de calcul d'efforts pour ses appuis au sol autre que les contacts du moteur.
- Coût mesuré (réglages du jeu, 27–28 novembre 2026) : `1 ms` par pas pour 20 pièces liées, `3 ms` pour 40, `8 ms` pour 80.

**Module** — `crates/physics-structures` (`fracture.rs` pour la méthode des coupes). Implémenté.

## Sources

Consultées le 28 novembre 2026.

- [Engineering ToolBox — compression et traction](https://www.engineeringtoolbox.com/compression-tension-strength-d_1352.html), [pierres](https://www.engineeringtoolbox.com/stone-masonry-strength-d_1833.html), [bois](https://www.engineeringtoolbox.com/timber-mechanical-properties-d_1789.html).
- Wikipédia : [résistance à la traction](https://en.wikipedia.org/wiki/Ultimate_tensile_strength), [densités des éléments](https://en.wikipedia.org/wiki/Densities_of_the_elements_(data_page)), [cisaillement](https://en.wikipedia.org/wiki/Shear_strength), [boulons et vis](https://en.wikipedia.org/wiki/Screw#Mechanical_classifications), [mortier](https://en.wikipedia.org/wiki/Mortar_(masonry)), [soudage à l'électrode](https://en.wikipedia.org/wiki/Shielded_metal_arc_welding), [colle à bois](https://en.wikipedia.org/wiki/Wood_glue).
- [Annexe nationale chypriote de l'EN 1996-1-1](https://moi.gov.cy/MOI/moiup/moi.nsf/All/05FE06BB537676ACC22585A100430DF8/$file/Cyprus_National_Annex_To_CYS_EN_1996-1-1_2005A1_2012_.pdf), non lue directement.

La méthode des raideurs et les formules de section sont des résultats classiques de résistance des matériaux, appliqués sans source consultée et vérifiés par des cas de statique.
