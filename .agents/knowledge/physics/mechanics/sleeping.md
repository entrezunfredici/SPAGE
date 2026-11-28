# Mise en sommeil des corps immobiles

**Objectif.** Ne plus recalculer ce qui ne change pas : un système à l'équilibre est conservé tel quel jusqu'à ce que quelque chose agisse sur lui.

**C'est une approximation**, désactivée par défaut (`Simulation::use_sleeping`). Le bac à sable l'active.

## Ce qui est conservé

Position et orientation, vitesses mises à zéro, et les **impulsions de contact** du pas d'endormissement, redonnées à chaque pas. Les efforts dans les structures voient donc toujours le poids des corps endormis, et leurs taux de travail ne sont pas recalculés. Les structures ne reclassent pas non plus leurs contacts : les appuis lissés restent ceux de l'endormissement, où ils avaient convergé pendant la durée d'immobilité, et reprennent au réveil.

## Endormissement

Les corps éveillés qui se touchent (à moins de `5 mm`) forment un groupe. Le groupe s'endort quand **chaque** membre :

1. n'a ni dépassé `0.02 m/s` (rotation comprise, au point le plus éloigné), ni bougé de plus de `1 mm`, pendant `0.5 s` ;
2. a reçu une impulsion de contact, et aucun choc, pendant le pas ;
3. a son centre de masse au moins `1 mm` à l'intérieur du polygone de ses points de contact, vus à la verticale (direction de l'impulsion reçue). Refusé, le groupe est réexaminé `0.5 s` plus tard.

La condition 3 écarte un corps posé au ras d'un appui, qui bascule d'abord très lentement. Sans elle, ce cas restait figé en l'air.

## Réveil

Le groupe entier se réveille, avant la résolution, quand un corps éveillé va l'atteindre pendant le pas ou le touche ; le réveil se propage aux groupes voisins. Il se réveille aussi : retrait d'un de ses corps ou d'un appui, changement de forme ou de rotation, impulsion appliquée, nouveau champ ou changement de repère.

## Hypothèses et limites

- Champs **constants dans le temps**. Un corps portant ses propres modèles de force ne dort pas ; rien ne dort dans un repère non inertiel.
- L'énergie cinétique résiduelle est annulée à l'endormissement (au plus `½ m v²` avec `v = 0.02 m/s`).
- Une dérive très lente (pile qui glisse de moins de `1 mm` en `0.5 s`) est arrêtée.
- Une sphère, ou un corps posé sur une ligne, n'a pas de polygone d'appui : il ne dort jamais.
- Le critère 3 est **nécessaire, pas suffisant** pour un équilibre stable.
- Dans un tas, un seul corps agité garde tout le groupe éveillé.
- Les résultats diffèrent de ceux sans sommeil.

## Choix propres au projet

Les groupes, le sommeil après une durée d'immobilité et le réveil au contact ou à la destruction d'un contact suivent les moteurs cités. Les valeurs, le critère 3 et la conservation des impulsions ne viennent pas des sources.

**Module** — `engine-core` : `sleep.rs`, `simulation.rs`. Implémenté. Cas dans les [cas de référence](../../../validation/reference-cases.md).

## Sources

Consultées le 28 novembre 2026.

- Box2D, *Simulation*, « Sleep parameters » : sommeil d'un groupe au repos, réveil par collision ou destruction d'un contact ([documentation](https://box2d.org/documentation/md_simulation.html)).
- Jolt Physics, architecture, « Sleeping », lue en résumé : îlots, critère sur le déplacement ([documentation](https://jrouwe.github.io/JoltPhysics/)).
