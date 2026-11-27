# ADR 0019 — Fixations, efforts et rupture

- **Statut** — accepté, révisable
- **Date** — 28 novembre 2026

## Contexte

Les blocs étaient seulement posés et incassables. La demande : choisir à la pose un type de fixation dépendant des matières, et que les constructions puissent casser. L'enrichissement des matériaux (métaux et alliages) a été demandé ensuite.

## Options examinées

- **Contraintes articulaires dans le solveur** — générales, mais molles et imprécises en chaîne avec de forts rapports de masse.
- **Pièces fixées fondues en un corps, efforts calculés à part** — retenu : stable, peu coûteux, exact pour les arbres.
- **Éléments finis** — la voie prévue pour la matière ([ADR 0013](0013-transformable-matter.md)) ; trop tôt.

## Décision

1. Nouveau domaine `physics-structures` : matériaux, fixations, efforts, assemblages ([fiche](../../knowledge/physics/mechanics/structures.md)).
2. Le moteur fournit les impulsions de contact par pièce, les assemblages à masses données, les pièces orientées et l'écart entre deux formes. Le dernier corps mobile peut être retiré.
3. Pose en deux temps : placer, puis choisir la fixation. Compatibilités selon les familles de matériaux.
4. Valeur sans source : remplacée par une estimation **signalée**.
5. D'abord les liaisons, puis, à la demande de l'auteur le même jour, la **rupture dans les pièces** par la méthode des coupes et la résistance des matériaux. La rupture progressive et la plasticité restent à faire avec la matière ([ADR 0013](0013-transformable-matter.md)). Le jalon V0.5 est entamé avant la fin de la V0.4.
