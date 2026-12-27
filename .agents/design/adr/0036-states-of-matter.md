# ADR 0036 — États de la matière et liquide qui durcit

- **Statut** — acceptée : le responsable a demandé les états de la matière selon la pression et la température, avec leurs changements, comme premier pas de la thermodynamique
- **Date** — 27 décembre 2026

## Contexte

Le liquide à surface libre ne portait pas de chaleur, et rien ne disait dans quel état est une matière. L'[ADR 0013](0013-transformable-matter.md) prévoit de faire fondre les **solides** par particules sur grille. Le feu et les explosions sont renvoyés à un autre chantier.

## Options examinées

- **Équation d'état complète** (IAPWS-95, Span et Wagner entier) — précise partout, mais lourde et propre à chaque substance ; inutile tant qu'aucun solveur n'utilise les volumes.
- **Courbes d'équilibre publiées et enthalpie par morceaux** — exactes sur les frontières entre états, approchées pour les chaleurs.
- **Pour la lave : particules sur grille** — un nouveau solveur, alors que la grille du liquide existe et est validée.
- **Pour la lave : enthalpie par maille et solide très visqueux** — réutilise tout ; le solide flue au lieu de casser.

## Décision

1. Crate `physics-thermal`, sans grille ni corps : `Substance` (état, équilibre, énergie) et `Melting` (fusion à pression fixée). Elle ne dépend que d'`engine-core`.
2. `FreeSurfaceFlow::with_heat` transporte l'énergie, la conduit et fait durcir le liquide par sa viscosité. `physics-fluids` dépend de `physics-thermal`.
3. L'accélération de la chaleur (`with_haste`) est une option annoncée comme non physique ; valeur 1 par défaut.
4. Scènes `lave` (refroidit et durcit) et `etats` (cinq substances, température et pression réglables).

## Conséquences

- Eau, CO₂, fer, aluminium et cuivre ; une autre substance demande ses courbes et leurs sources.
- L'ébullition dans l'écoulement et la fonte des pièces sont venues ensuite : [ADR 0037](0037-melting-bodies-and-boiling.md).
- Le frottement variable rend le système plus raide : la matrice est assemblée une fois par pas.
