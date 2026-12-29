# ADR 0048 — Le magnétisme agit sur les pièces ordinaires

- **Statut** — acceptée : le responsable a demandé de lever les limites des circuits et de faire le champ magnétique
- **Date** — 29 décembre 2026

## Contexte

Un moteur et un générateur doivent venir des lois et des contacts ([ADR 0045](0045-joints-made-of-contacts.md), [ADR 0047](0047-current-through-touching-parts.md)), pas de pièces « moteur ».

## Options examinées

- **Aimants réduits à des dipôles** — rapide, mais faux de près, là où un aimant sert.
- **Champ sur une grille de l'espace** — général, mais trop lourd pour des entrefers d'un millimètre.
- **Blocs aimantés, formule exacte du pavé** — juste au contact, coût limité aux pièces magnétiques.

## Décision

1. Blocs aimantés ; le fer est coupé en blocs dont l'aimantation est calculée.
2. Deux matières nouvelles, `AIMANT NEODYME` et `AIMANT FERRITE`. Le reste vient des matières existantes.
3. La force est donnée au moteur physique comme un champ (`ForceModel`), pas comme une impulsion : une impulsion passe pour un choc et fait rebondir ce qui est collé.
4. Une loi de force ne reçoit pas le numéro du corps. Il est reconnu à l'adresse de sa forme : sa position, prédite en fin de pas, peut dépasser l'aimant voisin.
5. `physics-electromagnetism` dépend désormais d'`engine-core`, pour ses vecteurs. Un conducteur est calculé dans son volume et non plus comme une barre.

## Conséquences

- Aucun coût sans aimant ni courant fort. Scène `aimant` : 3 ms par pas. Tas de quarante pièces en mouvement : 28 ms, plus lent que le temps réel.
- Self, courants de Foucault et hystérésis restent à faire. L'allumage d'un moteur à essence demande la self.
