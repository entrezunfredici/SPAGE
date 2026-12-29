# ADR 0049 — L'inertie des courants et le freinage magnétique

- **Statut** — acceptée : le responsable a demandé de lever les limites de l'[ADR 0048](0048-magnetism-without-special-parts.md)
- **Date** — 29 décembre 2026

## Contexte

Le courant s'établissait d'un coup et un aimant tombait librement dans un tube de cuivre. Il manquait donc l'étincelle, qui servira à allumer un moteur, le transformateur, le freinage et la preuve qu'un moteur peut tourner.

## Options examinées

- **Une pièce « bobine » avec une self donnée** — simple, mais contraire aux [ADR 0045](0045-joints-made-of-contacts.md) et [0047](0047-current-through-touching-parts.md).
- **Champ calculé sur une grille de l'espace** — général, mais trop lourd.
- **Flux entre bouts de conducteur** — la bobine vient de la forme du fil. Coût limité aux circuits dont le courant change.

## Décision

1. Le flux de chaque boucle est la somme des potentiels de tous les bouts de courant et du fer. Le pas est implicite.
2. Les courants de Foucault utilisent les mêmes mailles que les courants ordinaires.
3. Le freinage est rendu implicite, pour les six mouvements du corps ensemble.
4. Le moteur d'essai est une roue de Faraday : un disque, un aimant, un balai, tous tenus par contact. Son pivot est en bronze huilé.
5. `engine-core` n'est pas modifié.

## Conséquences

- Objets fournis : bobine, tube de cuivre, roue de Faraday. Scènes `bobine` et `roue`.
- Coûts en release, pour un pas de 8,3 ms : `aimant` 3,3 ms, `bobine` 2,3 ms, `roue` 19 à 21 ms, tas de quarante pièces 32 à 33 ms. Les deux dernières sont plus lentes que le temps réel.
- La batterie chauffe à vitesse réelle et les pièces 30 fois plus vite. C'est gardé : sinon la batterie bouillirait en quelques secondes.
- Restent : arc qui dure, hystérésis, aimant porté par la pièce qui tourne.
