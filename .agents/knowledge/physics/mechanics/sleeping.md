# Mise en sommeil des corps immobiles

**Objectif.** Ne plus recalculer ce qui ne change pas : un système à l'équilibre est conservé tel quel jusqu'à ce que quelque chose agisse sur lui.

**C'est une approximation**, désactivée par défaut (`Simulation::use_sleeping`). Le bac à sable l'active.

## Ce qui est conservé

Position et orientation, vitesses mises à zéro, et les **impulsions de contact** du pas d'endormissement, redonnées à chaque pas comme des appuis. Les efforts dans les structures voient donc toujours le poids des corps endormis, et leurs taux de travail ne sont pas recalculés. Les structures ne reclassent pas non plus leurs contacts : les appuis lissés restent ceux de l'endormissement, où ils avaient convergé pendant la durée d'immobilité, et reprennent au réveil.

## Endormissement

Les corps éveillés qui se touchent (à moins de `5 mm`) forment un groupe. Le groupe s'endort quand **chaque** membre :

1. n'a ni dépassé `0.02 m/s` (rotation comprise, au point le plus éloigné), ni bougé de plus de `1 mm`, pendant `0.5 s` ;
2. a reçu une impulsion de contact, et aucun choc, pendant le pas. Un choc entre deux corps immobiles depuis `1 s` (ou avec le décor) ne compte pas : dans une haute pile, les appuis laissent un reste de vitesse que la détection continue rattrape à chaque pas comme un choc ;
3. a son centre de masse au moins `1 mm` à l'intérieur du polygone de ses points de contact, vus à la verticale : direction opposée à la force des champs et des modèles, que les contacts équilibrent chez un corps immobile (l'impulsion reçue si cette force est nulle). La somme calculée des contacts, mal convergée, penchait de 2° dans une pile de 100 m, assez pour refuser à tort une tranche de 34 m. Refusé, le groupe est réexaminé `0.5 s` plus tard.

La condition 3 écarte un corps posé au ras d'un appui, qui bascule d'abord très lentement. Sans elle, ce cas restait figé en l'air.

## Réveil

Le groupe entier se réveille, avant la résolution, quand un corps éveillé va l'atteindre pendant le pas ou le touche ; le réveil se propage aux groupes voisins. Il se réveille aussi : retrait d'un de ses corps ou d'un appui, changement de forme ou de rotation, impulsion appliquée, nouveau champ ou changement de repère.

## Contact léger

En option, corps par corps (`Simulation::set_light_touch`, avec la poussée `F` qu'il exerce au plus) : un personnage, qui reçoit une impulsion à chaque pas, ou une boule, qui n'a pas de polygone d'appui, ne s'endorment jamais et tenaient éveillé tout ce qu'ils touchent. Un corps de poids `P` tel que `F ≤ 1 % P` s'endort et dort sans tenir compte de ce contact, et arrête l'autre comme un décor fixe. Il se réveille quand :

- la poussée reçue pendant le pas dépasse quand même `1 % P` ;
- les chocs reçus pendant le pas pourraient lui donner plus de `1 cm/s` (la moitié du seuil d'immobilité).

Un corps plus léger garde les règles ordinaires : il est poussé, et réveille son groupe. Limites : la poussée est absente des efforts lus chez le dormeur ; un corps plus de cent fois plus haut que large pourrait basculer sous `1 %` de son poids, et resterait debout ; un petit morceau sur lequel le personnage s'appuie tient encore éveillé tout ce qui le touche. Valeurs propres au projet.

## Sommeil partiel

En option (`Simulation::use_partial_sleeping`) : quand un groupe ne peut pas dormir en entier, une **partie** peut s'endormir seule. Elle comprend les corps qui remplissent les conditions 1 à 3, et dont :

- tous les appuis dorment, sont fixes ou font partie de la partie, de proche en proche vers le bas. Un appui est un contact qui pousse le corps dans le sens de l'impulsion totale qu'il reçoit ;
- tous les voisins restés éveillés reposent sur elle : l'impulsion que chacun en reçoit est à moins de 45° de sa propre direction d'appui. Une partie touchée de côté par un corps éveillé, par exemple coincé dans un mur, ne dort pas.

Un contact qui porte moins de `5 %` de l'impulsion totale reçue par le corps ne compte dans aucune de ces deux règles : un appui presque vide, au ras d'une arête, ne retient rien.

La partie endormie garde ses impulsions internes et celles du décor. Ses contacts avec les corps restés éveillés sont recalculés à chaque pas, comme contre un décor fixe. Leur somme, à l'endormissement, est sa **charge**. Ces corps la touchent sans la réveiller ; elle se réveille quand :

- la charge s'écarte de plus de `5 %` du poids de la partie (en impulsion par pas, `Σ |impulsion reçue|` de ses membres) ;
- l'un de ces contacts est un choc ;
- un corps éveillé va l'atteindre avec un déplacement supérieur à `5 mm` sur le pas ;
- dans tous les cas déjà prévus pour un groupe entier, dont le retrait d'un corps qui la touchait.

Ce mode reprend l'idée de la **propagation des chocs** de Guendelman, Bridson et Fedkiw (2003, §8) : ordonner les corps du sol vers le haut, puis traiter les niveaux inférieurs comme de masse infinie. Ici, un niveau inférieur immobile est figé pour plusieurs pas, et non pendant une seule passe de la résolution.

Mesures du 22 décembre 2026, avec un cube qui ne peut pas dormir posé au sommet :

- pile de 4 cubes : 3 cubes dorment ; le sol porte les 4 poids à `2 %` près ;
- mur jointif de 5 × 4 cubes : les 20 dorment ; le pas, en régime établi (pas 480 à 720, 150 itérations), passe de 0,59 ms en sommeil ordinaire à 0,034 ms ;
- mur de 10 × 3 : les 30 dorment, et le pas passe de 4,8 à 0,037 ms ;
- mur de 10 × 6 : rien ne dort, même en sommeil ordinaire et sans le cube agité ; avec 150 itérations, ce mur ne s'immobilise pas en 6 s (environ 480 ms par pas).

Sans la seconde règle, un mur coupé en morceaux se gelait puis se réveillait sans fin : les frottements latéraux des voisins éveillés faisaient varier la charge. Sans le seuil de `5 %`, un appui presque vide au ras d'une arête suffisait à retirer un corps, et par lui tout le mur.

## Hypothèses et limites

- Champs **constants dans le temps**. Un corps portant ses propres modèles de force ne dort pas ; rien ne dort dans un repère non inertiel.
- L'énergie cinétique résiduelle est annulée à l'endormissement (au plus `½ m v²` avec `v = 0.02 m/s`).
- Une dérive très lente (pile qui glisse de moins de `1 mm` en `0.5 s`) est arrêtée.
- Une sphère, ou un corps posé sur une ligne, n'a pas de polygone d'appui : il ne dort jamais. Voir « Contact léger » pour ce qui le porte.
- Le critère 3 est **nécessaire, pas suffisant** pour un équilibre stable.
- Dans un tas, un seul corps agité garde tout le groupe éveillé, sauf en sommeil partiel, et seulement pour ce qui est sous lui et sur quoi il repose.
- Sommeil partiel : une charge qui varie lentement, de moins de `5 %` du poids de la partie, n'est pas suivie. La partie réagit avec un pas de retard à une variation de charge : elle se réveille à la fin du pas où celle-ci est vue.
- Les résultats diffèrent de ceux sans sommeil.

## Choix propres au projet

Les groupes, le sommeil après une durée d'immobilité et le réveil au contact ou à la destruction d'un contact suivent les moteurs cités. Les valeurs, le critère 3 et la conservation des impulsions ne viennent pas des sources. Les moteurs cités endorment un îlot **en entier** : le sommeil partiel, ses deux règles, ses seuils et le contrôle de charge sont propres au projet. Seule l'idée d'un ordre du sol vers le haut, avec des niveaux inférieurs figés, vient de Guendelman et al.

**Module** — `engine-core` : `sleep.rs`, `simulation.rs`. Implémenté. Cas dans les [cas de référence](../../../validation/reference-cases.md).

## Sources

Consultées le 28 novembre 2026, sauf mention.

- E. Guendelman, R. Bridson, R. Fedkiw, « Nonconvex Rigid Bodies with Stacking », *ACM Transactions on Graphics* 22(3), SIGGRAPH 2003, §8.1 « Contact graph » et §8.2 « Shock propagation » ([article](https://www.cs.ubc.ca/~rbridson/docs/rigid_bodies.pdf)). Consulté le 22 décembre 2026.

- Box2D, *Simulation*, « Sleep parameters » : sommeil d'un groupe au repos, réveil par collision ou destruction d'un contact ([documentation](https://box2d.org/documentation/md_simulation.html)).
- Jolt Physics, architecture, « Sleeping », lue en résumé : îlots, critère sur le déplacement ([documentation](https://jrouwe.github.io/JoltPhysics/)).
