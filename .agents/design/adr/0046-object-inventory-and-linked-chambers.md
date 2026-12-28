# ADR 0046 — Inventaire d'objets et volumes qui communiquent

- **Statut** — acceptée : demandée par le responsable
- **Date** — 28 décembre 2026

## Contexte

Le responsable demande un inventaire d'objets, de l'étagère à la machine à vapeur, faits avec les lois de la physique, et que le joueur puisse enregistrer les siens. Une soupape en fait partie.

## Options examinées

- **Objets à comportement propre** (soupape ou moteur programmés) — rapides, mais contraires aux ADR 0044 et 0045.
- **Objets faits de pièces ordinaires** — rien ne les distingue d'une construction à la main ; il faut décrire une construction et la refaire à l'identique.

## Décision

1. Un objet est un nom et la liste des opérations qui le construisent (poser, percer, motoriser, remplir), au format des scénarios. Posé, il n'existe plus en tant qu'objet : ce sont des pièces.
2. Enregistrer part de la pièce visée et suit les fixations et les contacts. Les pièces cassées sont laissées de côté et comptées ; le décor de départ est refusé.
3. Les objets du joueur sont des fichiers `objets/*.spo`, hors de Git. Un fichier illisible est sauté.
4. Une fente mène dehors, nulle part ou dans un autre volume. Gaz et eau passent d'un volume à l'autre ; masse et énergie se conservent. Deux volumes se réunissent si leur cloison part, et se séparent si une pièce la rebouche.
5. Une soupape est une pièce posée sur un trou : son poids et la pression décident seuls.
6. Pas de moteur à combustion interne avant l'électricité (décision du responsable) : il lui faut un allumage.

## Conséquences

- 14 objets fournis, dont une chaudière à soupape et deux machines à vapeur.
- Un clapet posé dedans, sur un trou vers le dehors, n'est pas plaqué par la pression.
- La première machine fait bouillir l'eau dans son cylindre. Son échappement est une lumière que le piston découvre.
- La « machine à soupapes » a une chaudière séparée. Deux cames de l'arbre soulèvent les clapets d'admission et d'échappement : la vapeur usée sort pendant toute la remontée, au lieu d'être recomprimée. Une soupape de sûreté limite la chaudière à environ 0,75 bar.
- Trois choses l'arrêtaient : la vapeur condensée sur l'acier froid (d'où un cylindre en chêne), le frottement à sec des paliers, de la bielle et des cames (d'où le PTFE et le bronze huilé), et une admission trop longue qui vidait la chaudière.
- Son foyer produit plus de vapeur qu'il n'en faut en régime : la soupape de sûreté s'ouvre par moments.
