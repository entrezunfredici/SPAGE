# ADR 0052 — Élan gardé par les contacts, fer mieux coupé et vitesse

- **Statut** — acceptée : le responsable a demandé de corriger ce qui restait limité en électricité et en magnétisme
- **Date** — 29 décembre 2026

## Contexte

Après l'[ADR 0051](0051-lone-plates-and-group-braking.md), le fer était attiré 15 à 31 % trop peu, un aimant calé sur une arête n'était tenu que par 6 fois son poids, et deux aimants serrés contre une plaque changeaient d'élan. Cet écart se répétait : 1,3 % en 20 pas.

Sa cause est dans le moteur de contact. Écarter deux corps qui se recouvrent demande un travail, que chacun payait sur sa propre vitesse, chute comprise. Dans un groupe en vol, les vitesses retirées ne se compensaient pas.

## Options examinées

- **Champ moyenné sur chaque bloc de fer** — ne change presque rien à la force. Écarté.
- **Mailles plus fines pour le freinage à dix fois la vitesse propre** — il en faut deux à quatre fois plus. Écarté : le temps réel d'abord.
- **Tirer fort sur toute arête immobile un instant** — le contact fige parfois deux aimants emmêlés, qui étaient ensuite projetés. Écarté : il faut une pièce d'appui et un quart de seconde sans bouger.
- **Faire payer ensemble aussi les groupes posés** — un bloc soulevé de moins d'un dixième de millimètre restait figé. Écarté.
- **Effet en retour d'une plaque isolée sur le circuit voisin** — programmé puis retiré : le courant s'établit en un ou deux pas, l'effet arrivait un pas trop tard et ne se mesurait pas.

## Décision

1. Dans `engine-core`, un groupe de corps en vol, qui n'a touché aucun appui pendant le pas, paie la séparation ensemble, sur son mouvement relatif. Les groupes posés, les corps à rotule et les repères tournants gardent l'ancienne règle.
2. Les coupes du fer tombent sous les bords de l'aimant, où l'aimantation change d'un coup. Une grande plaque est toujours coupée, même parmi d'autres pièces.
3. Un aimant calé sur une arête est tenu de toute sa force s'il n'a pas bougé pendant 30 pas (un quart de seconde) et si l'autre pièce est fixe ou dix fois plus lourde.
4. Une pièce immobile dont les voisines n'ont pas bougé garde ses contacts électriques. Au-delà de douze métaux près d'aimants, sans batterie, chacun a moins de mailles. Les influences entre blocs de fer sont calculées par plusieurs fils.

## Conséquences

- Coûts en release, pour un pas de 8,3 ms : `roue` 8 ms (9 à 10 avant), tas de quarante pièces 11 à 13 ms (14 à 17), `aimant` 6 ms (4, à cause du fer mieux coupé). Dans le tas, le magnétisme ne prend plus que 2 à 5 ms, le reste vient surtout des contacts.
- Un aimant lancé contre un bloc d'acier depuis 40 positions restait de travers 5 fois ; plus jamais.
- Limites laissées telles quelles : freinage une fois et demie trop fort à dix fois la vitesse propre de la plaque (environ 100 km/h pour 1 cm de cuivre), et plaque isolée sans effet sur le circuit.
