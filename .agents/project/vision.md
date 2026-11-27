# Vision du projet

SPAGE vise un moteur de simulation multiphysique et de jeu 3D en Rust. La même simulation doit pouvoir s'exécuter en ligne de commande, servir de référence à des tests et, à terme, alimenter une visualisation interactive.

La V0.1 vise la translation newtonienne de particules ponctuelles dans un repère 3D. Un premier programme doit pouvoir partir de conditions initiales explicites, calculer une trajectoire à pas fixe et exporter ses états. La chute libre et le projectile sans traînée donnent des solutions analytiques indépendantes pour vérifier le mouvement.

Après ce jalon, la feuille de route prévoit les corps rigides et les premiers contacts, puis le rendu maison et la sandbox. Les domaines multiphysiques demandent chacun des hypothèses, des échelles, des interfaces et des validations propres. Le projet développe ses solveurs et son rendu. Les bibliothèques d'infrastructure peuvent être adoptées lorsque leur apport est identifié.

L'ambition d'ensemble est volontairement très grande et elle est maintenue. Le développement est progressif : un jalon exécutable et vérifié à la fois.

Le moteur visera deux modes réalistes. **SimulMax** calcule tout et reste la référence la plus fidèle. **Optimix** ne calcule que l'essentiel, selon la distance et l'influence des objets, avec un écart borné et mesuré par rapport à SimulMax ([ADR 0007](../design/adr/0007-reference-frames-and-simulation-modes.md)).

Pour les fluides, SimulMax résoudra l'écoulement et son interaction avec les objets ; Optimix choisira parmi plusieurs paliers de modèles ([ADR 0011](../design/adr/0011-fluid-simulation.md)).

La matière est transformable : les objets se déforment, cassent, fondent ou se corrodent, les constructions sont libres et les planètes peuvent être creusées ([ADR 0013](../design/adr/0013-transformable-matter.md)).

Le monde visé est **inventé et généré de façon procédurale**, avec des planètes régies par des lois réalistes ([ADR 0008](../design/adr/0008-procedural-world.md)).

Voir la [feuille de route locale](roadmap.md) et la [présentation générale](../../README.md).

## Cible de jeu

Un « Minecraft de la physique » : construire, casser et transformer un monde où la physique est réelle. On construit **un moteur puis un jeu** sur ce moteur, sans éditeur tant qu'il n'est pas nécessaire ([ADR 0018](../design/adr/0018-engine-then-game.md)).
