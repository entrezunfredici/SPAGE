# ADR 0044 — Gaz enfermé dans ce que le joueur construit

- **Statut** — acceptée : demandée par le responsable
- **Date** — 28 décembre 2026

## Contexte

Les machines thermiques étaient des bilans, sans lien avec les corps. Le responsable a refusé une pièce « cylindre » toute faite : le mouvement doit venir des lois.

## Options examinées

- **Pièce spéciale cylindre-piston** — simple, mais rien d'autre ne marcherait.
- **Gaz résolu maille par maille** — il faudrait des mailles plus fines que le jeu du piston : bien trop lent.
- **Une pression par volume fermé, trouvé par la géométrie** — juste si les pièces vont bien moins vite que le son.

## Décision

1. Troisième option ([fiche](../../knowledge/physics/thermodynamics/enclosed-gas.md)). Gaz dans `physics-thermal`, volumes dans `physics-coupling`.
2. Recherche seulement autour d'une pièce posée ou chauffée ; ensuite, suivi à chaque pas.
3. L'aire est la dérivée du volume mesuré, et la poussée totale est nulle : une boîte ne se pousse pas elle-même.
4. Joint supposé de 2 mm dans chaque fente : les pièces du jeu n'en ont pas.
5. Eau, vapeur et air à l'équilibre, à une seule température : bilan d'énergie exact et toujours stable, plutôt qu'une vitesse d'évaporation à régler.
6. Un volume qui cède sous pression souffle avec l'énergie de son gaz.
7. PTFE ajouté pour les pièces qui glissent, plutôt qu'un frottement caché entre un piston et son puits.
8. Scènes `piston` et `vapeur`, construites avec les pièces du joueur.

## Conséquences

- Couvercle qui cliquette, piston qui monte et verre qui éclate sortent du calcul, sans règle propre.
- Suite possible : axes, bielles et soupapes, combustion enfermée.
