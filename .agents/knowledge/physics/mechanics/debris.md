# Débris à sens unique

**Objectif.** Calculer moins quand une structure s'effondre : les petits morceaux sont nombreux et presque sans masse. Sur l'immeuble de `building_collapse`, à 2 s, les morceaux de moins de 20 kg sont 55 % des pièces et 2,3 % de la masse.

**C'est une approximation**, désactivée par défaut (`Simulation::set_debris`, corps par corps). Le bac à sable s'en sert en mode éco seulement, donc jamais au laboratoire.

## Modèle

Un débris subit les autres corps, qui ne le sentent pas (couplage à sens unique, O'Brien, Zordan et Hodgins 2000). À chaque pas de durée `h` :

1. les autres corps sont résolus comme si les débris n'existaient pas ;
2. chaque débris est résolu **seul**, avec les mêmes contacts, chocs et frottement que les autres corps. Ce qui l'entoure est pris de **masse infinie** et suit son mouvement déjà calculé.

Il n'y a pas de contact entre deux débris. Ils ne forment donc jamais de grand groupe et se partagent entre les fils.

**Borne de vitesse.** Heurté par un corps de masse infinie et de vitesse `V`, un corps de vitesse `u` repart au plus à `u + 2 V` (choc élastique). L'énergie cinétique du débris (kg·m²/s²), rotation comprise, est ramenée à `½ m (u + 2 V)²`, où `u = √(2 E / m)` compte sa rotation et `V` (m/s) est la plus grande vitesse d'un point de ce qui l'entoure. Sans elle, un éclat pincé pourrait être éjecté bien plus vite.

**Immobilité.** Un débris dont aucun point ne dépasse `0,05 m/s` pendant 30 pas n'est plus calculé, tant qu'aucun corps calculé n'atteint sa boîte englobante. Un changement de la scène (corps retiré, forme, loi) les réveille tous.

## Dans le bac à sable

Un morceau de casse de moins de `20 kg`, libre, devient un débris s'il naît quand au moins 60 pièces sont éveillées. Ces deux seuils sont des choix, tirés des masses mesurées ci-dessus. Il le reste, même si le mode éco est coupé ensuite : redevenu ordinaire, il pourrait chevaucher ses voisins.

## Ce qui est négligé

- La quantité de mouvement et l'énergie échangées ne sont pas retirées aux autres corps : un débris peut **recevoir** de l'énergie sans que personne n'en perde (`2,1 kJ` au pire pas sur `murs-beton-verre`, pour `149 kJ` d'énergie cinétique au plus). Les autres corps n'en gagnent pas.
- Les débris se traversent : un tas de petits éclats est trop plat. Ils ne portent rien, ne calent rien et ne freinent rien. Une dalle descend un peu plus bas que sur de vrais gravats.
- Un corps léger lancé (boule de 20 kg) ignore des éclats de masse voisine.
- Un débris ne se casse plus et ne fait pas de bruit : ses contacts ne sont pas dans `contact_impulses`, ni son énergie dans `energy_balance`.
- Pincé entre deux gros corps, un débris n'a pas de place : il peut les chevaucher.

## Vérification

Dans `crates/physics-dynamics/tests/debris.rs` :

- les autres corps suivent la **même trajectoire au bit près**, avec ou sans débris ;
- un débris se pose à moins de `1 mm` de son appui, s'immobilise, puis tombe si l'appui est retiré ;
- écrasé sous un cube de 500 kg (12 départs), il ne passe pas sous le sol et n'est pas éjecté ;
- point de sauvegarde restauré au bit près.

Effondrement de l'immeuble, deux départs voisins, calcul complet puis avec débris (gros morceaux : 20 kg et plus) :

| | 1 s | 1,5 s | 2 s |
| --- | --- | --- | --- |
| Hauteur moyenne des gros morceaux (m), complet | 4,33 ; 3,80 | 3,55 ; 2,82 | 2,16 ; 1,91 |
| avec débris | 4,05 ; 3,81 | 3,47 ; 2,69 | 2,89 ; 1,78 |
| Rayon contenant 90 % de leur masse (m), complet | 3,34 ; 3,30 | 3,68 ; 3,41 | 4,54 ; 3,77 |
| avec débris | 3,31 ; 3,35 | 3,41 ; 3,75 | 4,11 ; 4,42 |
| Énergie dissipée (kJ), complet | 448 ; 688 | 841 ; 1207 | 1379 ; 2341 |
| avec débris | 448 ; 476 | 887 ; 1422 | 1645 ; 2464 |

L'écart avec et sans débris est du même ordre que l'écart entre deux départs du même calcul. Deux départs ne suffisent pas à exclure un petit biais.

## Source

J. F. O'Brien, V. B. Zordan, J. K. Hodgins, « Combining Active and Passive Simulations for Secondary Motion », *IEEE Computer Graphics and Applications* 20(4), 86-96, 2000, doi:10.1109/38.851756. Résumé consulté. Le choix des débris, la borne de vitesse et les seuils sont propres à SPAGE.

**Code :** `crates/engine-core/src/simulation/debris.rs` ; `Scene::lighten` dans le bac à sable.
