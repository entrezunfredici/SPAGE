# Atomes et molécules

Module : `crates/physics-molecular`. Scène : `molecule`. Décision : [ADR 0059](../../../design/adr/0059-molecules-in-their-own-frame.md).

## Phénomène et objectif

Construire une molécule atome par atome, trouver sa forme au repos, la voir vibrer et réagir, juger si elle tient, et en déduire le comportement d'un corps fait de cette molécule, que l'on peut poser dans le monde s'il est solide.

## Référentiel et unités

Repère de la molécule : origine au centre de masse, sans translation ni rotation d'ensemble au départ. L'API est en SI (m, s, kg, J, K). Le calcul du champ de forces se fait en Å et kcal/mol, unités de sa table.

## L'atome

Numéro atomique, masse atomique standard, électrons rangés en sous-couches par l'ordre de Madelung (`1s 2s 2p 3s 3p 4s 3d 4p 5s 4d 5p`), électrons de la couche externe, doublets non liants `(externes − liaisons) / 2`, énergie de première ionisation (donnée, non calculée). Éléments : H à Zn, Ge, As, Se, Br, Kr, Zr, Mo, Pd, Ag, Sn, I, Xe, W, Pt, Au, Pb. Charges formelles de −2 à +2 : un non-métal chargé se lie comme l'élément qui a autant d'électrons (CO, ozone, nitro, ammonium).

## Le champ de forces (UFF)

Énergie = liaisons + angles + torsions + sorties du plan + van der Waals + électrostatique.

| Terme | Forme | Remarques |
| --- | --- | --- |
| Liaison | `½ k (r − r0)²` | `r0 = ri + rj + r_BO − r_EN` ; `r_BO = −0,1332 (ri + rj) ln n` ; `r_EN = ri rj (√χi − √χj)² / (χi ri + χj rj)` ; `k = 664,12 Zi Zj / r0³` |
| Angle | série en `cos θ` | droit `1 + cos θ` ; trigonal `(1 − cos 3θ)/9` ; octaédrique `(1 − cos 4θ)/16` ; tétraédrique `C0 + C1 cos θ + C2 cos 2θ` |
| Torsion | `V/2 (1 − s cos nφ)` | `V`, `n`, `s` selon les hybridations, divisé par le nombre de torsions autour de la liaison |
| Sortie du plan | `K (C0 + C1 sin Y + C2 cos 2W)` | C, N, O plans et P ; `Y` : angle entre la liaison et la normale au plan |
| Van der Waals | `D [(x/r)¹² − 2 (x/r)⁶]` | paires à trois liaisons ou plus, ou non liées ; moyennes géométriques ; sans coupure |

Ordre de liaison : 1,5 dans un cycle aromatique de six carbones ou azotes, 1,41 pour une liaison amide.

**Charges** (QEq) : les électronégativités s'égalisent sur chaque morceau, qui garde sa charge formelle ; interaction écrantée à la manière d'Ohno. La part induite est multipliée par `0,84`, pour que l'eau porte `−0,83` sur l'oxygène comme le modèle TIP3P. La liaison hydrogène vient de ces charges, sans terme propre. Les charges sont calculées à la forme donnée, puis tenues fixes.

**Cinq ou six doublets** (non-métaux) : bipyramide trigonale ou octaèdre, doublets en position équatoriale puis opposée ; chaque paire de voisins reçoit son angle, d'après la forme de départ. **Cycles de trois ou quatre atomes** à sommet plan : angles de 60/150 et 90/135 degrés, comme RDKit. **Métaux** : droit, trigonal, tétraédrique, plan carré (Ni, Pd, Pt, Au) ou octaédrique selon le nombre de voisins.

**Ajout propre à ce code** : pour les formes droite, trigonale et octaédrique, une barrière `4 k_angle (cos θ − ½)²` sous 60 degrés écarte le faux minimum à 0. RDKit emploie une barrière exponentielle qui, reprise telle quelle, était discontinue et bloquait la relaxation.

## Réactions

En mouvement réactif, les liaisons suivent une loi de Morse de même raideur, de profondeur égale à l'énergie de liaison. Une liaison cède quand `α (r − r0) > 3` (90 % de son énergie) ; deux atomes à valence libre plus proches que 1,15 fois la somme de leurs rayons se lient. Un bain (Berendsen, 100 fs) tient la température ; un mur souple à 8 Å retient les morceaux ; la scène avance à 500 fs par seconde.

C'est un modèle grossier : une attaque d'un radical sur une molécule entière n'est pas suivie, aucune barrière de réaction n'est juste, et l'énergie saute quand les liaisons changent.

## Stabilité

- **Enthalpie de formation** (gaz) : valeur mesurée pour les corps courants ; sinon Joback ; sinon atomisation moins énergies de liaison, avec résonance (150 kJ/mol par cycle aromatique, 80 par paire de charges) et tension des petits cycles (115 et 110 kJ/mol).
- **Décomposition** : les atomes forment oxydes métalliques, HF/HCl/HBr, eau, CO puis CO2, SO2 ; l'énergie libérée par kilogramme est la différence.
- **Tenue** : la liaison la plus faible cède en une heure à `T = D / (R ln(A t))`, `A = 1e15 s⁻¹`. Pour l'eau oxygénée : 411 K.
- **Jugement** : radical ; instable (forme non minimale ou `T < 293 K`) ; explosif (plus de 3 MJ/kg) ; fragile (`T < 450 K`) ; stable. Un sel ou un alliage est tenu pour stable.

## Le corps fait de la molécule

| Grandeur | Corps moléculaire | Sel (métal et non-métal) | Alliage (métaux seuls) |
| --- | --- | --- | --- |
| Fusion, ébullition | mesurées, Joback, ou règle grossière | `14 U^0,656`, `U` de Kapustinskii ; calée sur NaCl et MgO | moyenne par atome |
| Densité | volume de van der Waals (Zhao) sur 0,68 (solide) ou 0,55 (liquide) | cristal cubique d'ions au contact | volumes additifs |
| Résistances | cohésion, `E ≈ 4 ×`, traction `E/2000` | sel gemme, à proportion de `U` | moyenne par atome |
| Feu | chaleur de combustion par la loi de Hess | non | non |

Dans le monde : un **solide** s'inscrit comme matière (`X-` et la formule), de la famille des plastiques, des minéraux (sel) ou des alliages, donc conducteur. S'il brûle, ses pièces prennent feu comme le bois, à la température de tenue (700 K au plus). Un **liquide** ou un **gaz** n'a que sa fiche : il ne se verse pas. Les matières sont gardées dans `materiaux/`.

**Ces valeurs sont des estimations.** Les sels, les alliages et les corps hors de Joback ne donnent qu'un ordre de grandeur ; les résistances aussi. Les isomères et les polymorphes sont mal distingués, et les zwitterions mal prévus (la glycine réelle se décompose vers 230 °C, Joback la fait fondre vers 80 °C).

## La matière dans le monde

| Comportement | Règle | Nature |
| --- | --- | --- |
| Chaleur latente de fusion | Joback ; sel : 12 J/(mol·K) par ion ; métal : règle de Richard (`R` par atome) ; sinon `15 T_f` J/mol | estimation |
| Allumage d'un combustible | min(fusion, rupture, 700 K) ; 1,8 MJ/kg pour faire le gaz, comme le bois | choix |
| Détonation | température de rupture, au plus 700 K ; énergie `m × décomposition` | choix |
| Souffle | gaz à 100 bar : `V = 0,4 E / p`, rayon borné à ce que la boîte d'air suit | choix |
| Liquide versé | masse volumique de la fiche, viscosité de l'eau | simplification |

Le chalumeau apporte 100 kW/m², soit environ 1 200 K à l'équilibre : un corps qui fond plus haut ne fond pas.

## Méthodes numériques

- **Forme au repos** : FIRE, jusqu'à un gradient inférieur à `1e-4` kcal/mol/Å ; la forme est secouée et reprise jusqu'à trois fois. C'est le minimum **le plus proche**, pas forcément le plus bas.
- **Mouvement** : Verlet vitesse, sans bain thermique. La scène avance de 0,17 fs par pas (20 fs par seconde de jeu).
- **Température** : `2 E_c / ((3N − 6) k_B)`. Au départ, l'énergie de mouvement vaut le double de celle demandée, qui se partage ensuite avec l'énergie de forme.
- **Vibrations** : approximation harmonique, dérivées secondes par différences finies, matrice pondérée par les masses, rotations de Jacobi.

## Hypothèses et limites

- **60 atomes au plus** (limite gardée à la demande du responsable).
- Mécanique **classique** ; la **mécanique quantique n'est pas résolue** : ni orbitales, ni spin, ni couleur, ni magnétisme, ni conduction d'un corps moléculaire. Les vibrations de l'hydrogène à température ambiante sont mal rendues.
- Réactions grossières (voir plus haut).
- Un assemblage fini d'atomes ne décrit pas un réseau : diamant, silice ou polymères longs ne sont pas reconnus comme tels.
- Charges approchées ; pas de polarisation pendant le mouvement.
- Lanthanides et actinides absents. Sept voisins ou plus non traités.
- Torsion non définie quand trois atomes s'alignent : à haute température, un angle proche de 180 degrés peut perturber la conservation de l'énergie.
- Chiralité non choisie.

## Vérification

Voir les [cas de référence](../../../validation/reference-cases.md#atomes-et-molécules).

## Sources

- A. K. Rappé, C. J. Casewit, K. S. Colwell, W. A. Goddard III, W. M. Skiff, « UFF, a full periodic table force field for molecular mechanics and molecular dynamics simulations », *J. Am. Chem. Soc.* **114**, 10024 (1992). **Article non relu.**
- RDKit, `Code/ForceField/UFF` et `Code/GraphMol/ForceFieldHelpers/UFF/Builder.cpp` (licence BSD), lus le 31 décembre 2026 : paramètres, formules et règles repris de là. <https://github.com/rdkit/rdkit>
- E. Bitzek et al., « Structural relaxation made simple », *Phys. Rev. Lett.* **97**, 170201 (2006) : FIRE, écrit de mémoire.
- Coefficients de Joback : `thermo` de C. Bell (licence MIT), `thermo/group_contribution/joback.py`, lu le 31 décembre 2026 ; K. G. Joback et R. C. Reid, *Chem. Eng. Commun.* **57**, 233 (1987), non relu.
- A. K. Rappé, W. A. Goddard III, *J. Phys. Chem.* **95**, 3358 (1991) (QEq) ; Y. H. Zhao et al., *J. Org. Chem.* **68**, 7368 (2003) (volumes) ; équation de Kapustinskii : **non relus**.
- Masses atomiques, ionisations, électronégativités, énergies de liaison et d'atomisation, rayons ioniques, propriétés des métaux, valeurs des corps courants, géométries et fréquences mesurées : **écrits de mémoire, non relus à la source**.
