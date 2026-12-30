# ADR 0054 — Jonctions P-N entre les pièces

- **Statut** — acceptée : le responsable a demandé les semi-conducteurs
- **Date** — 30 décembre 2026

## Contexte

Le courant passe par les pièces qui se touchent ([ADR 0047](0047-current-through-touching-parts.md)), par des lois linéaires. Une diode, une DEL et une cellule solaire demandent une loi non linéaire.

## Options examinées

- **Composants tout faits** (objet « diode ») — contraire au principe des matières et des contacts. Écarté.
- **Porteurs calculés dans le volume** (dérive et diffusion) — la zone de charge fait moins d'un micromètre, les pièces sont en centimètres. Écarté.
- **Contact entre une pièce P et une pièce N suivant la loi de Shockley** — retenu.

## Décision

1. Six matières : silicium, AlInGaP (rouge) et InGaN (bleu), chacune en P et en N.
2. Un contact P-N est une jonction. Le circuit est résolu par la méthode de Newton.
3. Toute face d'une pièce dopée est métallisée : contact ohmique sur toute son aire. Sans cela, l'étranglement d'un contact sec bloquerait tout courant.
4. Au soleil, une jonction au silicium débite si son côté N regarde le soleil sans rien devant lui. Le côté N est pris aussi mince que dans une vraie cellule, quelle que soit la taille de la pièce.

## Conséquences

- En vrai, deux morceaux posés l'un contre l'autre ne font pas une jonction : il faut un seul cristal. Le jeu l'ignore.
- Transistor (ajouté le même jour) : une pièce de silicium de 12 mm au plus entre deux pièces du type contraire est une base, et le courant la traverse (Ebers et Moll). Les transistors sont résolus ensemble à chaque tour de Newton. Le gain dépend de l'épaisseur de la base et du dopage des côtés (`N+`, `P+`).
- Effet de champ (ajouté ensuite) : sur une base, une plaque isolante et un métal font une grille, qui ouvre un canal entre les deux côtés (Shichman et Hodges), avec les valeurs d'une puce et non celles de la plaque posée.
- La jonction n'a ni capacité ni claquage à rebours. Près d'une bobine coupée, elle est linéarisée autour de son courant du pas.
