# ADR 0045 — Liaisons mécaniques faites de contacts

- **Statut** — acceptée : demandée par le responsable
- **Date** — 28 décembre 2026

## Contexte

Le joueur veut construire des mécanismes, dont une machine à vapeur. Le moteur a des rotules exactes, mais le responsable demande que les liaisons viennent des contacts.

## Options examinées

- **Rotules et glissières posées en jeu** — exactes et rapides, mais des pièces spéciales, sans jeu, frottement ni rupture propres.
- **Contacts seuls** — rien à ajouter au solveur, et tout ce que le joueur perce ou empile peut devenir une liaison ; plus coûteux, sensible au montage.

## Décision

1. Contacts seuls ([fiche](../../knowledge/physics/mechanics/contact-joints.md)).
2. Le frottement est porté par chaque pièce, plus par le corps entier.
3. Un cylindre visé dans un trou s'y centre avec 1 mm de jeu et n'y est pas fixé.
4. Un moteur se pose sur une pièce ronde ou percée. Il s'appuie sur le monde : c'est un outil de jeu.
5. `BRONZE HUILE` ajouté pour les paliers.
6. Dans la recherche de la profondeur d'un recouvrement (EPA), arrêt dès que le polyèdre a plus de `2n` faces pour `n` sommets, et repli sur la plus petite séparation sûre déjà vue. Un axe presque parfaitement aligné dans son trou faisait doubler les faces à chaque tour, et figeait le calcul.
7. Scènes `moteur` (machine à vapeur) et `mecanismes` (engrenage, came, levier).

## Conséquences

- La machine à vapeur tourne sans aucune loi de liaison ni de moteur, son démarreur mis à part.
- Un mauvais montage se coince ou casse, comme en vrai.
- Les rotules du moteur restent disponibles si un mécanisme demande plus de précision.
