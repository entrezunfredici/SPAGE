# ADR 0021 — Calcul parallèle dans le cœur

- **Statut** — acceptée, révisable
- **Date** — 13 décembre 2026

## Contexte

Le solveur déformable (`physics-deformable`) était entièrement en série, alors que la machine de développement a 16 fils. Les modules physiques ne doivent pas gérer eux-mêmes les fils : ils décrivent ce qu'ils calculent, et le cœur décide de la répartition selon la taille du travail et la puissance de la machine.

## Options examinées

| Question | Options | Retenu |
| --- | --- | --- |
| Où | Chaque module appelle `rayon` ; une crate dédiée ; un module de `engine-core` | **Module `compute` de `engine-core`** (ADR 0003 : pas de crate sans besoin vérifié) ; `engine-core` utilisait déjà `rayon` |
| Primitives | Ordonnanceur de graphe de tâches ; primitives de données parallèles | **Primitives** : `map`, `for_each_mut`, `sum`, `join`, `is_parallel` |
| Déterminisme | Sommes dans l'ordre des fils ; blocs de taille fixe | **Blocs de taille fixe** (`SUM_BLOCK = 1024`) : mêmes bits avec 1 ou 16 fils |
| Assemblage des forces (écritures concurrentes sur les sommets) | Verrous ou atomiques ; tableaux par fil ; assemblage « par sommet » | **Par sommet** : on additionne les contributions des éléments d'un sommet dans l'ordre croissant des éléments, donc **mêmes bits que la boucle en série** |
| Petits problèmes | Toujours parallèle ; seuil | **Seuil** (`SERIAL_BELOW = 2048` éléments, `SERIAL_SUM_BELOW = 32768` pour les sommes) et chemin série d'origine sans surcoût |

## Décision

1. `engine_core::Compute` (par défaut tous les cœurs, `Compute::serial()` pour les mesures, `with_threads(n)` pour fixer le nombre de fils). Un module physique le reçoit (`Solid::with_compute`).
2. Les modules ne choisissent ni le nombre de fils ni les seuils : ils appellent `map`, `for_each_mut`, `sum`.
3. `physics-deformable` dépend désormais de `engine-core` (couche fondamentale) ; `engine-core` ne dépend d'aucune crate physique.

## Conséquences

- Mesuré (release, bloc de 24 576 tétraèdres, un pas d'Euler implicite, 16 fils logiques) : 582 ms avec 1 fil, 187 ms avec 16 (×3,1). Forces seules : 14 ms contre 7 ms. Résultats **identiques au bit près** à ceux du calcul en série (`the_parallel_solid_gives_the_same_bits_as_the_serial_one`).
- Le bloc du bac à sable (192 tétraèdres) reste sous le seuil : il passe par le chemin série, sans changement de temps (23,4 ms par pas, mesuré avant et après).
- **Limites** : les opérations vectorielles du gradient conjugué (projections, mises à jour) et le Newton restent en série (loi d'Amdahl : ×3,1 sur 16 fils) ; `join` (calculs indépendants, par exemple deux solides) existe mais n'est pas encore utilisé ; pas de préconditionneur ; seuils choisis à la main, à régler par mesure.
- **Moteur de contacts** : les trois appels directs à `rayon` d'`engine-core` (premières prédictions de collision, écarts préparés, îlots de contacts) passent par `Compute`, avec leurs seuils d'origine (`PARALLEL_PAIRS = 512`, `SHARED = 32`, 2 îlots). `Simulation::set_compute` règle la politique ; le compte de cœurs n'est plus fait à part dans `solver.rs`. Le `Compute` est porté par la mémoire des écarts (`Gaps`), que toutes les fonctions de contact reçoivent déjà : pas de paramètre ajouté partout, mais un rangement qui devra être revu au prochain remaniement.
