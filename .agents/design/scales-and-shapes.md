# Échelles et formes

Document de réflexion, ouvert le 27 novembre 2026 ; ses propositions ont été acceptées le même jour. Il prépare l'[ADR 0014](adr/0014-body-representation.md). Rien n'est implémenté.

## Orientations données par le responsable du projet

- Plusieurs référentiels, et plusieurs **échelles** qui modélisent des choses différentes. À documenter.
- À l'échelle moléculaire, les atomes sont représentés par des sphères ; de même à l'échelle atomique si elle est traitée, pour les particules.
- À l'échelle macroscopique, on ne simule pas les molécules : on modélise des objets, avec des formes composées de polygones.
- Le moteur doit permettre des usages comme les jeux de construction : formes variées, interactions, outils de création.

Réponses du 27 novembre 2026 : les objets peuvent se déformer, se plier, casser, fondre, être rongés et rouiller ; les constructions sont libres, à partir de polygones prédéfinis ou libres selon la faisabilité ; les planètes peuvent être creusées et modifiées. Les conséquences sont dans l'[ADR 0013](adr/0013-transformable-matter.md).

## Échelles

| Échelle | Objets simulés | Représentation | Modèles |
| --- | --- | --- | --- |
| Subatomique | Particules et champs | La sphère n'est qu'un symbole d'affichage | Mécanique quantique : un domaine à part, non planifié |
| Atomique et moléculaire | Atomes, molécules | Sphères | Dynamique moléculaire classique : forces d'interaction entre atomes |
| Macroscopique | Objets, matériaux, fluides | Formes, volumes, milieux continus | Mécanique, thermique, fluides |
| Astronomique | Planètes, étoiles | Sphères, puis relief | Gravitation, relativité |

Précautions :

- Représenter un atome par une sphère est une **approximation** : en dynamique moléculaire classique, les atomes interagissent par des forces à distance, et non comme des billes qui rebondissent. Elle cesse d'être valable quand les effets quantiques comptent (atomes légers, basses températures).
- Chaque échelle a ses unités commodes, ses pas de temps et ses lois. Le passage d'une échelle à l'autre (des atomes vers les propriétés d'un matériau) est un sujet de recherche en soi.
- **Échelle** et **référentiel** sont deux notions distinctes : un référentiel situe, une échelle choisit les modèles.

## Formes macroscopiques

Une forme existe sous plusieurs représentations, chacune pour un usage. La description créée par l'utilisateur fait foi ; les autres en sont dérivées.

| Représentation | Contenu | Usage |
| --- | --- | --- |
| Création | Primitives paramétrées, assemblages, polygones quelconques | Outils de construction |
| Surface | Maillage **de triangles** fermé | Volume, masse, inertie, flottaison, affichage |
| Collision | Primitives ou morceaux **convexes** | Détection des contacts |
| Matière intérieure | Tétraèdres, particules ou voxels ([à étudier](adr/0013-transformable-matter.md)) | Déformation, rupture, fusion, corrosion, creusement — activée au besoin |

### Pourquoi des triangles

- Trois points définissent toujours un plan ; quatre points peuvent ne pas être coplanaires.
- Tout polygone simple se découpe en triangles, et les cartes graphiques les traitent directement.
- L'utilisateur peut dessiner avec des quadrilatères ou d'autres polygones : le moteur les découpe.
- Une sphère ou un cylindre restent des **primitives** exactes pour la physique ; le maillage n'en est qu'une approximation.

### Pourquoi des morceaux convexes

Les algorithmes de contact courants (GJK) sont conçus pour des formes convexes. Une forme creuse est découpée en morceaux convexes, en général de façon approchée.

### Jeux de construction

Un assemblage est une liste de **pièces** (forme, matériau, position) reliées par des **liaisons** (rigide, charnière, glissière, rupture au-delà d'un effort). Cela rejoint la composition retenue dans l'[ADR 0006](adr/0006-central-engine.md). Les liaisons relèvent du jalon V0.5.

## Ordre de mise en œuvre

| Jalon | Formes |
| --- | --- |
| V0.3 | Sphère et plan |
| V0.4 | Boîte, formes convexes, maillage de triangles, assemblages rigides |
| V0.5 | Liaisons, formes creuses découpées en convexes |
| Plus tard | Volumes en tétraèdres ou voxels, outils de création |

## Questions ouvertes

1. Les échelles atomique et moléculaire doivent-elles interagir avec l'échelle macroscopique, ou rester des simulations séparées ?
2. Quel premier usage doit guider les choix ?

## Pistes de lecture, non encore consultées

Repérées par des résumés de recherche ; à ouvrir avant tout ADR, selon les [règles de recherche](../rules/research.md).

- E. Sifakis et J. Barbič, [cours SIGGRAPH sur les éléments finis pour les solides déformables](https://viterbi-web.usc.edu/~jbarbic/femdefo/).
- Cours de l'université Brown sur les [collisions et GJK](https://cs.brown.edu/courses/csci1950-u/lectures/04_advancedCollisionsAndPhysics.pdf).
- [Introduction aux simulations biomoléculaires](https://arxiv.org/pdf/1407.3752), pour les limites de l'approche classique.
