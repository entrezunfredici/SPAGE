# ADR 0011 — Simulation des fluides : résolue en SimulMax, par paliers en Optimix

- **Statut** — accepté, interprétation de « simulation totale » et paliers compris ; F1 et F2 faits ([ADR 0029](0029-grid-projection-for-flows.md), [ADR 0030](0030-volume-of-fluid-for-free-surfaces.md)), couplage et paliers à faire
- **Date** — 27 novembre 2026

## Contexte

Les corrélations et formules actuelles (traînée d'une sphère, poussée, masse ajoutée) ne couvrent ni les formes quelconques, ni les vagues et leur amortissement, ni l'effet d'un objet sur le fluide.

## Options examinées

- **Modèles réduits seuls** — rapides, limités aux cas qu'ils décrivent.
- **Simulation du fluide partout, dans tous les modes** — la plus générale, hors de portée en coût.
- **Fluide résolu en SimulMax, paliers en Optimix** — conforme aux [deux modes](0007-reference-frames-and-simulation-modes.md).

## Décision

1. **SimulMax** simule réellement le fluide : ses équations sont résolues dans l'espace, avec action réciproque entre fluide et objets.
2. **Optimix** choisit un niveau de modèle par objet et par zone, selon la distance et l'influence, en visant le réalisme.

## Sens de « simulation totale »

Résoudre **toutes** les échelles d'un écoulement turbulent (simulation numérique directe) coûte de plus en plus cher quand `Re` augmente. Pour une couche limite sur une plaque, X. Yang et K. Griffin estiment que le nombre de points croît comme `Re^2.05` et le coût comme `Re^2.91`, `Re` étant fondé sur la longueur de la plaque ([*Physics of Fluids* 33, 015108, 2021, version arXiv](https://arxiv.org/abs/2010.15307)). Les exposants dépendent de l'écoulement : multiplier `Re` par 10 multiplie ici le coût par environ 800.

SimulMax signifie donc : **fluide résolu, à la résolution la plus fine praticable**, avec un modèle de turbulence déclaré quand toutes les échelles ne peuvent pas l'être. La résolution, le modèle et l'erreur sont annoncés. Le temps réel n'est pas garanti.

## Paliers

| Palier | Méthode | Usage |
| --- | --- | --- |
| P0 | Formules et corrélations (existant) | Objets lointains ou peu influents |
| P1 | Modèles réduits : théorie linéaire des vagues, coefficients précalculés | Objets influents sans besoin de voir l'écoulement |
| P2 | Fluide résolu grossièrement | Zone d'intérêt élargie |
| P3 | Fluide résolu finement | SimulMax partout ; Optimix près de l'observateur |

## À résoudre

- **Méthode** — grille avec suivi de surface (volume de fluide, level set), particules (SPH), Boltzmann sur réseau ou combinaison. Non choisie ; à étudier au jalon F0. Piste repérée par une recherche et **pas encore ouverte** : une [revue de CFD pour les structures flottantes](https://www.engineering.org.cn/engi/EN/10.1016/j.eng.2025.11.008). Les mesures de Kramer et al. (2021) citées dans la feuille de route restent aussi à lire.
- **Transitions entre paliers** — conservation de la masse, de la quantité de mouvement et de l'énergie ; raccord aux frontières.
- **Matériel** — parallélisme CPU et GPU, à décider sur mesures.
- **Domaine** — quels fluides et quels volumes sont représentés dans un monde de la taille de planètes.

## Conséquences

Un domaine `physics-fluids` et son couplage avec les corps rigides deviennent un chantier majeur, après le socle mécanique. Les modèles P0 restent nécessaires : ils servent à Optimix et à contrôler le solveur. SimulMax lui-même ne devient fidèle pour les fluides qu'une fois ce solveur validé contre des références et des mesures.
