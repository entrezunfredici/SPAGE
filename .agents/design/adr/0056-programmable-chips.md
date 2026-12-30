# ADR 0056 — Puces programmables

- **Statut** — acceptée : le responsable a demandé microcontrôleurs, microprocesseurs et mémoires
- **Date** — 30 décembre 2026

## Contexte

Avec les transistors ([ADR 0054](0054-junctions-and-semiconductors.md)), une puce réelle en compterait des milliers au moins : le circuit ne peut pas les résoudre un à un.

## Options examinées

- **Assembler la puce transistor par transistor** — trop coûteux à calculer et à construire. Écarté.
- **Émuler un processeur existant** (jeu d'instructions réel) — programmes à assembler hors du jeu. Écarté pour l'instant.
- **Puce comme composant qui exécute un petit langage, reliée au circuit par ses broches** — retenu.

## Décision

1. Le comportement logique est calculé par un interpréteur ; le circuit ne voit que des résistances sur les broches.
2. Les puces restent des matières posées en pavés : les bornes sont des faces, les liaisons des contacts.
3. Ajout du condensateur et de la résistance au carbone.

## Conséquences

- Une exception au principe « tout vient de la matière » : le programme est un état porté par la pièce.
- La précision électrique d'une puce se limite à ses broches. Détail : [fiche](../../knowledge/physics/electromagnetism/chips.md).
