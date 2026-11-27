# ADR 0015 — ECS et formes ouvertes

- **Statut** — accepté. `hecs` retenu et en place ; formes ouvertes et corps multiples non implémentés
- **Date** — 27 novembre 2026
- **Remplace** — dans l'[ADR 0014](0014-body-representation.md), la liste de corps et la liste fermée de formes

## Contexte

La V0.3 introduit plusieurs corps. La suite prévoit des propriétés très variées (température, matériaux, état de la matière) et des formes libres.

## Options examinées

Liste de corps et `enum` de formes (ADR 0014) : plus simples aujourd'hui, à refondre si la variété augmente. ECS et formes ouvertes : plus complexes dès le départ, mieux adaptés à la suite.

## Décision du responsable du projet

1. Le monde est organisé en **ECS**, même s'il n'est pas exploité à fond au début.
2. Les formes sont **ouvertes** : un domaine ou un utilisateur peut en ajouter.

Les autres points de l'ADR 0014 restent : corps statiques, compatibilité des modèles, ordre reproductible, pas tout ou rien, ajout et retrait entre deux pas.

## Conséquences pour les formes ouvertes (proposition)

- Une forme fournit par un contrat son volume, ses dimensions caractéristiques et ce qu'il faut pour les contacts.
- Le compilateur ne peut plus signaler une paire de contact oubliée. Prévoir : une méthode **générique pour les formes convexes**, des méthodes exactes pour les paires simples (sphère-sphère, sphère-plan), la décomposition des formes creuses, et un **refus explicite** à la construction d'une paire non gérée.
- Un plan, infini, reste un cas particulier.

## Bibliothèque ECS

| Option | Version vue le 27 novembre 2026 | Remarque |
| --- | --- | --- |
| `hecs` | 0.11.2, MIT ou Apache-2.0 | Se présente comme minimale ; nous gardons la maîtrise de l'ordonnancement |
| `bevy_ecs` | 0.20.1, MIT ou Apache-2.0 | ECS du moteur Bevy ; le README exclut d'utiliser un moteur existant pour les systèmes fondamentaux |
| `shipyard` | 0.11.5, MIT ou Apache-2.0 | Non étudiée au-delà de sa fiche |
| Écrit par le projet | — | Maîtrise totale, du travail avant la première collision |

**Retenu : `hecs` 0.11.2**, avec une possibilité de repli. Seul le module `world.rs` d'`engine-core` le connaît ; aucun de ses types n'est public. L'ordre des corps est tenu par le projet, avec des identifiants propres, et ne dépend pas de l'ordre de parcours de l'ECS. Les solveurs d'éléments finis et de particules garderont leurs propres tableaux.
