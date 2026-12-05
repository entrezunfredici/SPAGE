# ADR 0013 — Matière transformable, construction et planètes modifiables

- **Statut** — besoins, système de calcul, principes et précisions acceptés ; rien n'est implémenté
- **Date** — 27 novembre 2026

## Besoins exprimés par le responsable du projet

1. Les objets macroscopiques peuvent se déformer, se plier, casser, fondre, être rongés, rouiller.
2. La construction produit des formes libres, à partir de polygones prédéfinis ou libres selon la faisabilité.
3. On peut creuser et modifier les planètes.

## Conséquence

Une surface seule ne dit pas ce qu'il y a dedans. Casser, fondre ou ronger change le volume et parfois le nombre d'objets. Il faut représenter **la matière**, et en déduire la surface.

## Principes acceptés

1. Un corps a une **forme**, des **matériaux** et un **état** (température, contraintes, dommage, corrosion), qui peuvent varier à l'intérieur.
2. Un objet reste **rigide** tant que rien ne le sollicite. La représentation détaillée est activée quand une transformation commence. C'est cohérent avec Optimix ; le seuil et l'erreur introduite sont à mesurer. SimulMax vise à ne pas dépendre de seuils économiques.
3. Une transformation conserve ce qui doit l'être : masse (matière corrodée ou fondue comprise), quantité de mouvement, énergie.
4. Les formes libres doivent être des solides **fermés et sans auto-intersection** ; l'outil le vérifie.
5. Une planète est une **base procédurale** plus les **modifications** enregistrées. Seules les zones touchées sont représentées en détail ([ADR 0008](0008-procedural-world.md)). Stocker un volume entier est exclu : une planète de la taille de la Terre contient environ `10^21 m³`.

## Système retenu

Choisi par le responsable du projet le 27 novembre 2026. Le choix s'appuie sur un jugement d'ingénierie, **pas encore sur des sources lues** ni sur des prototypes : un jalon d'étude doit le confirmer.

1. **Solides** — éléments finis en tétraèdres, **couplés dès le départ à un champ de température** dans la matière.
2. **Fusion** — près du point de fusion, les parties concernées passent aux particules sur grille.
3. **Granulats** (sable, gravier) — représentés par des grains posés les uns sur les autres.
4. **Casse**, en SimulMax comme en Optimix — les liaisons d'une construction cèdent, et la matière elle-même se rompt.

### Précisions acceptées

- Les propriétés des matériaux dépendent de la température avant la fusion ; la chaleur latente est comptée.
- Éviter les bascules répétées entre méthodes ; le retour à l'état solide reste à concevoir.
- En calcul explicite, des éléments d'1 cm en acier imposent un pas d'environ 2 µs (`h ≲ L / √(E/ρ)`) : étudier un calcul implicite.
- Les grains un par un (méthode des éléments discrets) ont une limite : 1 m³ de grains d'1 mm en contient environ un milliard. Prévoir une représentation continue des grandes masses, annoncée quand elle est utilisée.
- Dans un assemblage, c'est la partie la plus faible qui cède d'abord, liaison ou matière, selon le calcul.
- Les deux modes diffèrent par la finesse (résolution, suivi de la fissure), à préciser.

## Décision du 6 décembre 2026 : déformation des solides

Choisie par le responsable du projet : **éléments finis en tétraèdres, le plus réaliste**, pour la déformation élastique et plastique. **SimulMax** est le moteur de réalisme maximal ; **Optimix** est le moteur temps réel (précision du responsable du projet, 6 décembre 2026). Si ce modèle se révèle trop coûteux pour le temps réel, il est **réservé à SimulMax**. Optimix recevrait alors des modèles plus légers, à comparer à SimulMax sur des cas de référence (écart borné et mesuré, [ADR 0007](0007-reference-frames-and-simulation-modes.md)) :

1. plasticité des liaisons d'une construction (une liaison plie ou s'étire avant de rompre) ;
2. poutres élastiques et plastiques (flexion d'Euler-Bernoulli, puis plasticité).

Ces deux modèles légers sont **à voir** : ils ne sont pas engagés. Le jalon M0 doit d'abord confirmer le choix sur des sources lues.

## Méthodes examinées

| Méthode | Convient à | Difficulté |
| --- | --- | --- |
| Pièces rigides et liaisons | Constructions, ruptures aux joints | Pas de rupture dans la matière |
| Éléments finis en tétraèdres | Déformation, flexion | Remaillage à la rupture |
| Particules sur grille (méthode des points matériels) | Grandes déformations, rupture, changement de phase | Coût |
| Voxels ou champ de distance | Creuser, corrosion, chaleur | Surface à reconstruire, finesse limitée par la grille |

L'étude confirmera le système retenu à partir de sources lues, et traitera le terrain et la corrosion.

## Domaines nécessaires

Mécanique des matériaux (déformation, rupture), thermique (fusion), chimie (rouille, corrosion — nouveau domaine), et leur couplage. Chacun demande ses modèles et ses validations.

## Constructions libres : progression retenue

1. Pièces prédéfinies assemblées.
2. Formes extrudées ou dessinées à partir de polygones libres.
3. Modification libre de la matière (tailler, souder, creuser).

## Conséquences

La V0.3 reste limitée aux sphères et aux plans, mais sa représentation des corps doit pouvoir recevoir matériaux, état et changement de nombre de corps (rupture, fusion de pièces).

## Pistes de lecture, non encore consultées

- C. Jiang et al., « The material point method for simulating continuum materials », cours SIGGRAPH 2016, [doi:10.1145/2897826.2927348](https://doi.org/10.1145/2897826.2927348) (référence issue d'un résumé de recherche ; un lien direct vers le PDF s'est révélé mort).
- W. Solowski et al., « Material point method: Overview and challenges ahead », *Advances in Applied Mechanics* 54, 2021 ([résumé seul consulté](https://research.tudelft.nl/en/publications/material-point-method-overview-and-challenges-ahead)).
- T. Ju et al., [*Dual contouring of Hermite data*](https://www.cs.wustl.edu/~taoju/research/dualContour.pdf), 2002.
- E. Sifakis et J. Barbič, [cours sur les éléments finis](https://viterbi-web.usc.edu/~jbarbic/femdefo/).

### Sources repérées pour le jalon M0 (résultats de recherche seulement, pas encore lues en entier)

- M. Müller, M. Gross, « Interactive Virtual Materials », Graphics Interface 2004 : tétraèdres à déplacement linéaire, rigidité « warped » (rotation par élément), élastoplasticité et rupture en temps réel ([PDF](https://matthias-research.github.io/pages/publications/GI2004.pdf)). Limite signalée par la littérature : la rigidité « warped » néglige des différentielles de rotation et peut être instable.
- E. Sifakis, J. Barbič, *FEM Simulation of 3D Deformable Solids*, cours SIGGRAPH 2012 et livre Springer 2016 : mesures de déformation, lois de comportement non linéaires, discrétisation en tétraèdres ([page du cours](https://viterbi-web.usc.edu/~jbarbic/femdefo/)).
- J. F. O'Brien, A. W. Bargteil, J. K. Hodgins, « Graphical Modeling and Animation of Ductile Fracture », ACM TOG 21(3), 2002 : plasticité de von Mises, écrouissage cinématique simple, limite d'élasticité finie, couplée à la rupture ([page](https://ri.cmu.edu/publications/graphical-modeling-and-animation-of-ductile-fracture)).
- Validation envisagée : poutre en porte-à-faux (flèche `F L³ / 3 E I`, fréquence propre d'Euler-Bernoulli), barre en traction, convergence en maillage ; à fixer en M0.
