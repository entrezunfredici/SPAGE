# ADR 0035 — Gaz qui se dilate et corps dans l'air

- **Statut** — acceptée : le responsable a demandé de lever les limites de l'[ADR 0034](0034-slow-warm-air.md) et de mettre les objets dans l'air
- **Date** — 26 décembre 2026

## Contexte

L'air lent de l'ADR 0034 valait pour une trentaine de degrés d'écart, ignorait les corps, et son modèle de tourbillons n'était comparé à aucune mesure.

## Options examinées

- **Pousser les corps par la loi de traînée** ([ADR 0032](0032-drag-of-any-shape.md)) — peu coûteux, mais l'air ne contourne rien et le vent traverse les pièces.
- **Corps par parts de faces et pression couplée**, comme dans le liquide ([ADR 0031](0031-coupled-pressure-for-floating-bodies.md)) — l'air et le corps agissent l'un sur l'autre ; la pression demande un solveur itératif.
- **Gaz compressible complet** — inutile pour l'air lent, pas limité par la vitesse du son.

## Décision

1. Corps par parts de faces, avec adhérence à la distance réelle du bord. Pas de loi de traînée en plus : elle compterait deux fois.
2. Gaz parfait à petit nombre de Mach en option (`Heat::as_gas`), boîte fermée. Boussinesq reste disponible.
3. Gradient conjugué préconditionné par le solveur direct. Sans corps ni gaz dilatable, l'ancien chemin est inchangé.
4. `Floating` sert au liquide et à l'air, par le trait `Medium` : deux implémentations réelles.
5. Scène `air` à 13 cm par maille pour tenir le temps réel ; 10 cm à la précision maximale.

## Conséquences

- Les grands écarts de température sont calculés. Un feu demande encore la combustion, le rayonnement et des ouvertures.
- Une pièce de quelques mailles est mal freinée si elle est anguleuse (chiffres dans la [fiche](../../knowledge/physics/fluid-dynamics/air-and-bodies.md)).
- Le modèle de tourbillons est comparé à un panache mesuré, qu'il ne retrouve que si la source couvre plusieurs mailles.
- La lave reste sans chaleur : `FreeSurfaceFlow` ne porte pas de température. *Levé par l'[ADR 0036](0036-states-of-matter.md).*
