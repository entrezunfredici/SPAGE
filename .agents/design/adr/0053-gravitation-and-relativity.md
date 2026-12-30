# ADR 0053 — Gravitation et relativité en domaines à part

Date : 30 décembre 2026. Statut : accepté (demande du responsable), implémenté.

## Problème

Le responsable a demandé la gravitation et la relativité. Le moteur n'avait que la pesanteur uniforme. La feuille de route plaçait la relativité après le jalon G1 : la demande l'ouvre maintenant.

## Options

1. Brancher l'attraction mutuelle et la relativité sur `Simulation` et les pièces.
2. Deux crates autonomes, avec leurs propres états, et deux scènes.

## Décision

Option 2. Entre deux pièces d'une scène, l'attraction (`~1e-11 m/s²`) et les effets relativistes sont invisibles : les brancher sur le solveur à contacts coûterait sans rien montrer, et `ForceModel` ne voit qu'un corps à la fois. `physics-gravitation` porte le problème à N corps ; `physics-relativity` la relativité restreinte et les géométries de Schwarzschild et de Kerr (plan équatorial) et les ondes d'une binaire à l'ordre le plus bas. Les scènes `gravitation` et `relativite` dessinent leurs résultats, comme la scène `machine`.

## Règle pour la suite (décision du responsable, 30 décembre 2026)

En mode Optimix, le modèle dépend du lieu : **newtonien sur une planète, relativiste dans l'espace**, parce que Newton coûte moins. Mesuré : environ 1 ns par pas newtonien d'une particule contre 52 ns en relativiste (`cost_against_a_newtonian_step`, release, un seul essai, boucle isolée). La bascule n'est **pas codée** : le moteur n'a encore ni planète ni espace. Elle demandera un critère de limite (altitude ou sphère d'influence) et un raccord sans saut, à définir avec le jalon G2.

## Conséquences

- Les pièces posées dans ces scènes ignorent les astres ; le responsable a choisi de le garder ainsi.
- `O(N²)` direct. Coût d'un pas (release, Ryzen 7 5800H, un fil, un essai) : 100 corps 0,04 ms, 1 000 corps 3,9 ms, 3 000 corps 35 ms, 10 000 corps 393 ms. Au-delà de 1 000 environ, il faudra les regroupements du jalon G2.
- Un corps rapide de `Simulation` reste newtonien.
