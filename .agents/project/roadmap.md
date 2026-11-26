# Feuille de route

L'ambition long terme est maintenue. Chaque jalon livre quelque chose d'exécutable et de vérifié avant d'ouvrir le suivant.

## Socle et mécanique

| Jalon | Livrable | Critère de sortie |
| --- | --- | --- |
| V0.0 Fondations | Toolchain, workspace Cargo, intégration continue | Formatage, Clippy et tests passent depuis la racine et en CI |
| V0.1 Translation | Pas fixe, particule, gravité uniforme, intégrateur, CLI et export CSV | Mouvement libre, chute, convergence, projectile et export vérifiés |
| V0.2 Forces dépendant de l'état | Ressort, traînée, comparaison d'intégrateurs | Oscillateur harmonique : convergence, stabilité et énergie vérifiées. Cas de référence pour la traînée |
| V0.3 Premières collisions | Sphères et plans, rebonds | Chocs élastiques et inélastiques comparés aux bilans attendus ; comportement aux grandes vitesses documenté |
| V0.4 Corps rigides | Orientation, inertie, moments | Rotation libre : bilans du moment cinétique et de l'énergie |
| V0.5 Contacts et contraintes | Frottement, empilements, articulations | Pile de boîtes stable sur une durée fixée ; plan incliné et pendule comparés à des références |

## Rendu et interaction

| Jalon | Livrable | Critère de sortie |
| --- | --- | --- |
| V0.6 Rendu minimal | Fenêtre, pipeline GPU, caméra, maillages | Une même simulation tourne en CLI et alimente l'affichage |
| V0.7 Sandbox | Scènes, contrôles, sauvegarde, tracés de débogage | Pas physique indépendant de la fréquence d'affichage ; scène rechargée à l'identique |

## Horizon long

L'ordre se décidera à l'ouverture de chaque chantier, avec un ADR.

| Chantier | Première étape envisageable |
| --- | --- |
| Matériaux et déformations | Élasticité linéaire |
| Thermodynamique | Conduction avec solution analytique |
| Fluides | Un écoulement simple de référence |
| Couplage multiphysique | Échange entre deux solveurs déjà validés |
| Électromagnétisme | Charge dans des champs uniformes |
| Gravitation et relativité | Problème à N corps, puis modèles relativistes spécialisés |
| Rendu avancé | Matériaux, éclairage, lancer de rayons |
| Moteur de jeu | Ressources, gameplay, éditeur |

## Prochaine action

La V0.1 est implémentée et vérifiée en local. Exécuter l'intégration continue pour clore la V0.0, puis ouvrir la V0.2 avec l'oscillateur harmonique. Voir l'[état actuel](current-state.md).

Les étapes détaillées sont dans la [boucle de simulation](../design/simulation-loop.md) et les [cas de référence](../validation/reference-cases.md). La présentation des phases figure dans le [README](../../README.md).
