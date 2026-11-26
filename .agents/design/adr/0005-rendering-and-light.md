# ADR 0005 — Rendu et lumière

- **Statut** — proposé, à décider à l'ouverture du jalon de rendu
- **Date** — 26 novembre 2026

## Contexte

Faut-il passer par un moteur de rendu, ou produire l'image par lancer de rayons à partir de la gestion de la lumière du moteur physique ? Le lancer de rayons est une technique de rendu : dans les deux cas il y a un renderer. La question porte sur ce qu'il partage avec la physique.

## Options examinées

- **Rastérisation seule** — rapide et interactive ; les ombres, reflets et éclairages indirects sont approchés.
- **Lancer de rayons seul, dans le moteur physique** — modèle de lumière unique et plus fidèle ; coûteux pour l'interactif, et la physique se retrouve liée à l'affichage (caméra, image, GPU).
- **Les deux, avec un socle commun** — plus de code, mais chaque mode a son usage.

## Proposition

Un renderer à deux modes, lisant les mêmes instantanés de simulation :

1. **Rastérisation** en premier (V0.6), pour l'interactif et le débogage.
2. **Path tracing** ensuite, comme rendu de qualité et référence pour juger les approximations de la rastérisation.

Les phénomènes optiques qui **agissent sur la simulation** (échauffement par rayonnement, par exemple) relèvent d'un solveur physique, validé comme les autres, sans dépendance au renderer.

Le renderer et ce solveur pourront partager des briques neutres : géométrie, intersection rayon-objet, structures d'accélération. Les extraire dans une crate commune quand le second usage existe. Les propriétés optiques physiques et les paramètres purement visuels restent distincts.

## Limites

Un rendu d'images et un transfert radiatif n'ont pas les mêmes grandeurs mesurées ni les mêmes exigences d'erreur. Le support du lancer de rayons matériel par `wgpu` est à vérifier au moment de la décision.
