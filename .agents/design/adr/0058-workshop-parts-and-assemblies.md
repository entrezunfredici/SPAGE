# ADR 0058 — Atelier : pièces modélisées et assemblées

- **Statut** — acceptée : demandée par le responsable
- **Date** — 31 décembre 2026

## Contexte

Le responsable demande un éditeur d'objets : modéliser des pièces, puis les assembler. Le bac à sable savait déjà dessiner un contour, percer, fixer et garder des objets (ADR 0046), mais seulement en posant des pièces dans la partie.

## Choix du responsable

- Un atelier dans le bac à sable, et non une application à part.
- Les formes existantes, plus des pièces tournées.
- Un assemblage par contraintes entre pièces (faces, axes).

## Décision

1. L'atelier n'avance jamais le temps : il montre une maquette, une scène nue refaite après chaque changement, avec les mêmes pose, perçage et contacts que le jeu.
2. Un assemblage est un objet de l'inventaire ; une pièce de la bibliothèque est un objet d'une seule pose, dans `pieces/`, hors de Git. Pas de nouveau format de fichier.
3. Une pièce tournée est une forme sur mesure : tronçons cylindriques ou coniques empilés, alésage traversant, rond à vingt-quatre côtés. Son alésage centre un axe posé en jeu, comme un trou percé. Son texte s'écrit `TOUR|alésage|bas,haut,longueur;…` (mm) là où un contour s'écrivait.
4. Les contraintes sont gardées : la pièce déplacée par `F` ou `X` suit celle à laquelle elle tient. La mouvoir dans un sens que la contrainte interdit la rompt (`RETOUR` annule). Le fichier de l'objet les écrit en lignes `contrainte`, sans effet en jeu.
5. Un objet de l'inventaire se rouvre dans l'atelier (`O`). Ses moteurs, machines et remplissages sont gardés tels quels.

## Conséquences

- Huit tronçons au plus, un objet ayant 64 morceaux au plus. L'alésage a 24 côtés jusqu'à deux tronçons, 12 jusqu'à cinq, 8 au-delà.
- Une pièce tournée roule encore sur un polygone : au-delà de 24 côtés, le calcul de son enveloppe convexe (en `n⁴`) devient trop lent.
- Un objet écrit avec des contraintes n'est pas lu par une version antérieure.
- Rouvert, un objet enregistré en jeu perd la nature de ses fixations au sol (toutes deviennent un scellement), et le point d'un remplissage ne suit pas les pièces déplacées.
