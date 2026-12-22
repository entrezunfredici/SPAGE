# Historique du projet

## 26 novembre 2026

- La base de conception a été documentée dans `.agents`. Elle couvre les responsabilités de la V0.1, la boucle à pas fixe et les premiers scénarios analytiques.
- Les choix déjà exprimés dans le README ont été formalisés dans les ADR [Rust](../design/adr/0001-rust.md) et [headless d'abord](../design/adr/0002-headless-first.md). La date correspond à leur formalisation.
- L'ambition long terme est confirmée, avec un développement progressif. La feuille de route est découpée en jalons avec critères de sortie, et le démarrage se fait avec deux crates ([ADR 0003](../design/adr/0003-start-with-two-crates.md)).
- V0.1 headless implémentée : translation à pas fixe, CLI et export CSV. Les cas de référence de translation passent en local.
- V0.0 et V0.1 closes après une exécution réussie de l'intégration continue.
- Moteur central `engine-core`, grandeurs typées, lois par traits ([ADR 0006](../design/adr/0006-central-engine.md)). Ressort et oscillateur harmonique vérifiés.
- Principe des référentiels et des modes SimulMax et Optimix accepté ([ADR 0007](../design/adr/0007-reference-frames-and-simulation-modes.md)).
- Critère d'influence précisé pour Optimix et jalons G1 (N corps) et G2 (Optimix) ajoutés à la feuille de route.

## 27 novembre 2026

- Le monde sera inventé et procédural ([ADR 0008](../design/adr/0008-procedural-world.md)).
- Traînée choisie selon le nombre de Reynolds, avec contrôle du domaine de validité ([ADR 0009](../design/adr/0009-drag-and-validity.md)).
- Flottaison d'une sphère et masse ajoutée ([ADR 0010](../design/adr/0010-added-mass.md)). Règle de recherche de sources académiques.
- Fluides : écoulement résolu en SimulMax, paliers de modèles en Optimix ([ADR 0011](../design/adr/0011-fluid-simulation.md)).
- V0.2 terminée en local : comparaison d'intégrateurs et choix par simulation ([ADR 0012](../design/adr/0012-integrators.md)).
- Besoins de matière transformable, de construction libre et de planètes modifiables ([ADR 0013](../design/adr/0013-transformable-matter.md)).

- Système retenu pour la matière : éléments finis et température, particules près de la fusion, grains, liaisons et rupture ([ADR 0013](../design/adr/0013-transformable-matter.md)).
- Principes de la matière transformable et des formes acceptés. Démonstration visée : un mur frappé qui se brise (V0.5). Représentation des corps proposée ([ADR 0014](../design/adr/0014-body-representation.md)).

- Monde en ECS et formes ouvertes ([ADR 0015](../design/adr/0015-ecs-and-open-shapes.md)).
- Moteur passé sur l'ECS `hecs` sans changement de résultats ([ADR 0015](../design/adr/0015-ecs-and-open-shapes.md)).
- Plusieurs corps dans un même monde, champs communs et modèles propres, sans interaction entre corps.
- V0.3 terminée en local : formes quelconques, corps fixes, chocs sans traversée, empilements au repos, lois lisant la forme ([ADR 0016](../design/adr/0016-contacts.md)). La première version (fin de pas, un contact à la fois) a été remplacée avant d'être commitée.
- Enseignement : résoudre un par un des contacts denses créait de l'énergie ; seul un test qui la mesure l'a montré.
- Rotation et frottement ajoutés en local ([ADR 0017](../design/adr/0017-rotation-and-friction.md)).
- Enseignement : la précision d'un rebond dépend surtout de l'intégrateur en vol libre.
- Première intégration continue réussie depuis `[WIP] core`, sur `0f5ad93` (Linux et Windows).
- Premier bac à sable 3D ([ADR 0018](../design/adr/0018-engine-then-game.md)), puis construction à la souris avec volume de matière.
- Verlet devient le défaut ; les contacts ne peuvent plus créer d'énergie.
- Fixations et rupture des liaisons, 92 matériaux ([ADR 0019](../design/adr/0019-structures.md)), puis rupture dans les pièces.
- Enseignement : une correction « physique » trop large (bilan d'énergie sur tous les contacts) a figé des corps en l'air ; c'est un essai de l'auteur qui l'a révélé, pas les tests.
- Enseignement : comparer au vol **exact**, pas à celui de l'intégrateur, sinon son erreur est imputée au contact et immobilise les corps.
- V0.4 terminée en local : référentiel accéléré ou en rotation, forces fictives comparées au calcul inertiel.
- Enseignement : au premier relevé, le lag à la casse venait de la résolution des contacts, pas de la fracture elle-même ; mesurer a évité d'optimiser la mauvaise partie.
- V0.5 terminée en local : frottement, structures, piles de 20 cubes, rotules et charnières, mur frappé ([ADR 0020](../design/adr/0020-joints-and-solver.md)). L'essai à la main de la casse par l'auteur reste à faire.
- Enseignement : la stagnation d'une haute pile venait du **cisaillement tangentiel** en bloc, pas de la normale ; seule la mesure du glissement par contact l'a montré (un pas plus petit n'aidait pas).
- Décision : déformation par éléments finis en tétraèdres, en SimulMax (réalisme maximal) ; Optimix (temps réel) pourra recevoir des modèles plus légers ([ADR 0013](../design/adr/0013-transformable-matter.md)).
- Décision (22 décembre 2026) : SimulMax et Optimix sont un seul moteur ; les valeurs par défaut sont SimulMax, chaque approximation est une option désactivée par défaut, dont l'écart est mesuré par un test ([ADR 0024](../design/adr/0024-simulmax-and-optimix-as-settings.md)).

Ajouter ici les jalons et enseignements qui restent utiles à la compréhension du projet. Git conserve le détail des changements.
