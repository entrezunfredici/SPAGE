# ADR 0050 — Arcs, mémoire du fer et freinage rapide

- **Statut** — acceptée : le responsable a demandé de poursuivre la correction des limites de l'[ADR 0049](0049-coils-eddies-and-wheel.md)
- **Date** — 29 décembre 2026

## Contexte

Un contact ouvert coupait net, le fer oubliait l'aimant qui l'avait touché, le freinage était trop fort à grande vitesse, et la roue comme les grands tas dépassaient le temps réel.

## Options examinées

- **Freinage rapide par une formule de plaque infinie** — immédiat, mais faux pour toute autre forme. Écarté.
- **Hystérésis à plusieurs seuils** — boucles plus fidèles, mais des mesures manquent pour nos aciers. Un seul seuil suffit à garder une aimantation.
- **Moins de mailles** — plus rapide, mais moins juste. Les calculs inutiles ont été ôtés à la place.

## Décision

1. Un contact qui s'ouvre devient un arc tant que la source fournit sa tension.
2. Le fer a une coercivité ; ce qu'il garde agit comme un aimant au-dessus de 0,05 T.
3. Les courants de Foucault voient leur propre champ quand le métal est balayé vite, dans 600 mailles au plus.
4. Deux corps libres sont freinés ensemble ; leur quantité de mouvement est conservée.
5. Un aimant au contact ne tire de toute sa force que posé face contre face.
6. La force d'un contact électrique est celle qui presse les faces, sans le frottement.
7. Les calculs lourds sont répartis entre fils, avec le même résultat quel que soit leur nombre. Le flux d'un circuit n'est refait que si son courant change ou si son chemin se déplace.

## Conséquences

- Coûts en release, pour un pas de 8,3 ms : `aimant` 4 à 5 ms, `bobine` 2 ms, `roue` 8,5 à 9,7 ms (20 avant), tas de quarante pièces 13 à 16 ms (33 avant), dont environ 5 pour le moteur physique. Le tas reste plus lent que le temps réel.
- `engine-core` n'est pas modifié. `physics-structures` écarte plus vite les pièces qui ne se touchent pas.
- Un aimant fixé au disque qui tourne était déjà bien traité : la roue tourne aussi dans ce cas.
- Restent : chaleur de l'hystérésis, courants de Foucault nés d'un courant variable, pièces de fer coupées grossièrement.
