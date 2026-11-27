# Rotation d'un corps rigide

**Objectif.** Faire tourner les corps : couples, chocs excentrés, roulement.

## Équations et unités

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `q` | Orientation (quaternion unitaire, corps vers monde) | sans unité |
| `ω` | Vitesse angulaire | rad/s |
| `L` | Moment cinétique autour du centre de masse | kg·m²/s |
| `I` | Tenseur d'inertie | kg·m² |
| `τ` | Couple | N·m |
| `h` | Pas de temps | s |

```text
dL/dt = τ
ω = I(q)⁻¹ L,   I(q) = R I_corps Rᵀ
E_rotation = ½ ω · L
```

## Inertie des formes (densité uniforme, par unité de masse)

| Forme | Moments principaux |
| --- | --- |
| Sphère de rayon `r` | `2r²/5` |
| Pavé de demi-côtés `a, b, c` | `(b² + c²)/3`, et permutations |
| Cylindre (rayon `r`, hauteur `H`) | axe `r²/2` ; travers `r²/4 + H²/12` |
| Capsule | cylindre et deux demi-sphères, au prorata des volumes |
| Polyèdre convexe | pyramides signées sur les triangles de la surface : `V = Σ a·(b×c)/6`, puis centre et covariance |
| Assemblage | somme des pièces et théorème de Huygens (pièces sans recouvrement) |

La **position d'un corps est son centre de masse** : enveloppes et assemblages sont recentrés (`center_offset`).

## Méthode numérique

- `L ← L + h τ`, couple évalué au début du pas. Sans couple, `L` est exact.
- Inertie isotrope : rotation exacte autour de `ω`.
- Sinon, **point milieu implicite** dans le repère du corps : résoudre `m* - m₀ + h/2 (J m*) × m* = 0` (Newton, `J = I_corps⁻¹`), puis tourner de `Cayley(h J m*)`. Énergie et moment cinétique d'un corps libre sont conservés à l'arrondi ; orientation d'ordre 2. Cette résolution est un choix du projet, non tiré des sources ci-dessous.

## Hypothèses et limites

- Corps rigides, homogènes. Pas de masse ajoutée de rotation, ni de traînée ou de couple dû à un fluide.
- La poussée d'Archimède s'applique au centre de masse (exact pour un corps homogène entièrement immergé). Une sphère flottante ne reçoit aucun couple.
- Pendant un pas, forces et contacts voient l'orientation du début du pas.
- Une forme sans propriétés de masse (plan, enveloppe plate, forme ajoutée sans elles) ne tourne pas.

**Module** — `engine-core` : `rotation.rs`, `mass.rs`. Implémenté. Cas dans les [cas de référence](../../../validation/reference-cases.md).

## Sources

Consultées le 27 novembre 2026.

- D. Baraff, *Rigid Body Simulation I*, cours SIGGRAPH 1997 : état, moment cinétique, tenseur d'inertie, couple ([PDF](https://www.cs.cmu.edu/~baraff/sigcourse/notesd1.pdf)).
- O. Lawlor, notes CS 482 : intégrales sur un solide par sa surface (théorème de la divergence), maillage fermé ([page](https://www.cs.uaf.edu/2015/spring/cs482/lecture/02_20_boundary.html)). La page renvoie à Mirtich (1996), non consulté ; les formules sont vérifiées par les tests contre le pavé exact.
