# ADR 0020 — Articulations (rotule, charnière) et résolution exacte des piles

- **Statut** — acceptée
- **Date** — 6 décembre 2026

## Contexte

La V0.5 demandait des articulations comparées à une référence et des piles de boîtes stables. Les contacts seuls (Gauss-Seidel projeté) ne tenaient que 8 cubes : un mode global (la tour qui bascule ou cisaille d'un bloc) converge presque pas.

## Options examinées

| Question | Options | Retenu |
| --- | --- | --- |
| Rotule | Ressort de pénalité ; multiplicateurs de Lagrange ; projection de position et de vitesse (SHAKE et RATTLE) | **SHAKE et RATTLE** : la liaison ne travaille pas, ordre 2 avec le terme de vitesse `Δ/h` |
| Charnière | Contrainte d'axe dédiée ; deux rotules sur l'axe | **Deux rotules** : aucun nouveau solveur |
| Butées et moteur | Solveur dédié ; changement de la rotation autour du pivot | **Rotation autour du pivot**, compatible avec les rotules, pour la charnière avec le monde |
| Rotules et contacts | Un seul système ; alternance | **Alternance** de la séparation des contacts et de la fermeture des rotules, 6 fois, la dernière étant celle des rotules |
| Hautes piles | Plus de passes ; sur-relaxation ; pas plus petit ; résolution exacte | **Résolution exacte** (Cholesky dense, ensemble actif) quand Gauss-Seidel stagne : `refine` |

Essayés sans succès sur les piles : sur-relaxation, compliance normale, quantité de mouvement sur les impulsions, frottement au centre du contact, pas de `1/240` et `1/480`.

## Décision

1. Rotule : `pin_to_world`, `pin_bodies`. Charnière avec le monde ou entre deux corps : `hinge_to_world`, `hinge_bodies`. Butées inélastiques et moteur à couple limité pour la charnière avec le monde (`set_hinge_limits`, `set_hinge_motor`).
2. `refine` dans `solver.rs` : toutes les 64 passes de Gauss-Seidel non convergées, 8 fois au plus par appel, résolution exacte de la poussée normale et du frottement adhérent des contacts qui poussent (au plus 800 inconnues). Les bornes (`F_n ≥ 0`, cône de Coulomb) sont tenues par un ensemble actif.

## Conséquences

- Pendule : période à `1e-5` pour toute amplitude, ordre 2 en pas de temps, énergie et pivot tenus. Pendule contre une sphère fixe : pivot à `1e-13 m`, pénétration `< 1e-9 m`, aucun gain d'énergie.
- Piles : 10, 14, 20 et 40 cubes tiennent 10 s ; 20 cubes 15 s en test. La suite de collisions passe de 110 s à 10 s.
- **Limites** : la tour de 20 cubes décroche vers 20-40 s ; les impulsions de contact et de rotule ne sont pas dans un même système ; pas de butées ni de moteur entre deux corps ; une rotule ne vaut qu'en repère inertiel, sur un corps qui a une forme, et le corps ne s'endort pas ; les rotules ne sont pas dans le bac à sable.

## Sources

Ryckaert, Ciccotti, Berendsen 1977 (SHAKE) ; Andersen 1983 (RATTLE) ; Baraff 1997 ; Silcowitz-Abel, Niebe, Erleben 2010 (sous-espace, **à vérifier dans l'article**). Détail dans les fiches [joints.md](../../knowledge/physics/mechanics/joints.md) et [contacts.md](../../knowledge/physics/mechanics/contacts.md).
