# ADR 0008 — Monde inventé et procédural

- **Statut** — orientation acceptée ; contraintes proposées ; rien n'est implémenté
- **Date** — 27 novembre 2026

## Contexte

Le moteur doit à terme faire vivre un monde avec des planètes. Sa nature influence la précision numérique et la représentation des corps.

## Options examinées

- **Système solaire réel** — données connues et vérifiables, mais un monde fixé.
- **Monde inventé et procédural** — variété et taille, sans référence réelle à laquelle comparer le contenu.
- **Les deux.**

## Décision

Le monde de SPAGE est **inventé et généré de façon procédurale**. Il obéit aux mêmes lois physiques réalistes que le reste du moteur. Des données astronomiques réelles pourront servir de cas de validation des lois, sans faire partie du monde.

## Contraintes proposées

1. **Séparation** — un générateur produit des corps et leurs propriétés ; la physique les simule sans connaître leur origine.
2. **Reproductibilité** — la même graine et la même version du générateur redonnent le même monde. On sauvegarde la graine, la version et les changements. Le générateur aléatoire est choisi et fixé par le projet.
3. **Cohérence des détails** — générer le détail d'un astre à l'approche ne change ni sa masse ni son influence ([ADR 0007](0007-reference-frames-and-simulation-modes.md)).
4. **Précision** — des référentiels locaux, et une hiérarchie de référentiels si le monde dépasse un système planétaire. Ordre de grandeur de l'écart entre `f64` voisins : 0,03 mm à la distance Terre-Soleil, 2 m à une année-lumière.
5. **Plausibilité** — les mondes générés doivent être physiquement viables (orbites, masses, densités) selon des critères à définir.

## Questions ouvertes

Étendue du monde (un système, plusieurs étoiles, au-delà) ; degré de réalisme du relief, des atmosphères et des climats, simulés ou approchés.

## Conséquences

La représentation des corps, à décider avant la V0.3, doit situer chaque corps dans un référentiel. La génération elle-même attend la gravitation entre corps (jalon G1).
