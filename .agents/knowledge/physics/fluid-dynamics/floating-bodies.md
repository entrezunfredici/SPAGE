# Corps rigides dans un liquide

**Objectif.** Faire agir l'un sur l'autre un liquide à surface libre et des corps rigides : flotter, couler, plonger, être porté par une vague (jalon F3).

Complète la [surface libre](free-surface.md), dont ce modèle garde la grille et les hypothèses.

## Équations

- Liquide : `∂u/∂t + (u·∇)u = g − ∇p/ρ`, `∇·u = 0`, `p = 0` à la surface.
- Corps : `M dV/dt = M g + F − ∮ p n dS` et `d(I ω)/dt = −∮ p (x − X) × n dS`.
- Contact entre eux : le liquide ne traverse pas la coque, `u·n = (V + ω × (x − X))·n`, mais y glisse.

| Symbole | Sens | Unité |
| --- | --- | --- |
| `M`, `I` | Masse et inertie du corps | kg, kg·m² |
| `V`, `ω`, `X` | Vitesse, vitesse angulaire, centre de masse | m/s, rad/s, m |
| `F` | Charge extérieure donnée par l'appelant | N |
| `n` | Normale sortante du corps | — |

La poussée d'Archimède et la masse ajoutée ne sont pas des lois en plus : elles sortent du calcul de la pression. **Ne pas y ajouter** `Buoyancy`, `FloatingSphere` ni `AddedMass`.

## Hypothèses et limites

- Liquide non visqueux par défaut ; avec `with_viscosity`, il adhère aux corps, freine aussi leur rotation, et la traînée est calculée. Sinon, la traînée est une loi ajoutée, sur demande (`with_drag`), celle d'un mouvement établi ; rien ne freine la rotation. La grille freine aussi un peu le corps à elle seule.
- Corps simples : boules, capsules, cylindres, pavés et leurs assemblages. Un corps plus mince qu'une ou deux mailles est mal vu.
- Surface à angle droit avec la verticale de la coque ; pas de mouillage.
- Eau plate exactement au repos seulement si la pesanteur suit un axe de la grille.
- Le vide remplace l'air : une poche enfermée sous un corps ne le porte pas.
- Avec une simulation (`Floating`) : la pesanteur doit être la même des deux côtés ; il ne voit pas les corps qu'on n'y a pas plongés.

## Méthode numérique

Couplage de Batty, Bertails et Bridson (2007), sur la grille de F2.

- **Coque** — chaque face de la grille porte la part de son volume laissée libre par les corps. Le débit y mélange la vitesse du liquide et celle du corps, selon ces parts.
- **Pression** — la vitesse du corps dépend de la pression, elle-même inconnue : les deux sont résolus ensemble. La matrice reste symétrique et un corps léger reste stable, sans sous-itération.
- **Surface dans le corps** — elle y continue à l'horizontale. Sous ou sur une coque presque horizontale, la maille voisine décide. Règle propre au projet.
- **Faces en fente** — entre l'eau et l'air, une face couverte à plus de moitié prend la vitesse du liquide voisin, sinon le filet qui la traverse s'emballe. Sous l'eau, seule une face libre à moins de 10 % et pincée entre deux corps, ou contre une paroi, est traitée ainsi. Règles propres au projet.
- **Vitesse prolongée hors du liquide** — près de corps, elle ne dépasse jamais celle des faces dont elle vient. Règle propre au projet.
- **Traînée** — [loi commune](../mechanics/drag.md), avec la vitesse moyenne du liquide dans une coquille autour du corps, en proportion de sa part mouillée. Autour d'une boule, la perturbation non visqueuse y a une moyenne nulle. L'impulsion est rendue à ce liquide. Linéairement implicite : un corps léger n'est pas renvoyé en arrière.
- **Volume** — le bord mobile des corps crée ou supprime un peu de liquide ; l'écart est rendu à la surface à chaque pas. Il ne s'accumule pas. Un corps ajouté en cours de route fait monter le niveau.
- **Temps** — corps et surface sont déplacés ensemble, par demi-pas.
- **Avec une simulation** — le liquide avance d'abord, puis donne son impulsion aux corps, et la simulation applique contacts et autres forces. Ce qu'elle a ajouté est redonné au liquide et le pas refait, jusqu'au même mouvement des deux côtés (à `10⁻³ g Δt` près). La simple répétition converge comme `m_a / (m + m_a)`, lentement pour un corps léger de masse ajoutée `m_a` ; Aitken l'accélère. L'appui du pas précédent sert de départ : une seule passe pour un corps posé, plusieurs lors d'un choc, 12 au plus. En direct, `with_stride(n)` n'avance le liquide qu'un pas sur `n`, son action étant répartie.

**Enseignements.**

- Remplacer aussi, sous l'eau, la vitesse des faces couvertes amortissait le corps à chaque pas : le premier creux tombait de `0,67` à `0,53` quand le pas était divisé par 4. Raffiner la maille seule ne le montrait pas : **vérifier aussi un pas plus court**.
- Prolonger la surface perpendiculairement à la coque mettait en mouvement l'eau au repos ; prolonger son plan faisait couler la boule.

- La première version divergeait quand deux corps libres se rapprochaient dans une vague : la vitesse prolongée hors du liquide dépassait celle du liquide, et l'advection la relisait. Tous les tests n'avaient alors qu'un corps libre : **essayer aussi plusieurs corps**.

**Coût** — environ 0,3 s par pas pour 101 000 mailles (Ryzen 7 5800H, release, Docker actif, un passage) : loin du temps réel.

**Cas de référence** — « Corps dans un liquide », dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `physics-fluids` (`Body`, `FreeSurfaceFlow::add_body`) et `physics-coupling` (`Floating`). Implémenté et vérifié. Visible dans les scènes `eau` et `lave` du bac à sable. Décisions : [ADR 0031](../../../design/adr/0031-coupled-pressure-for-floating-bodies.md) et [ADR 0032](../../../design/adr/0032-drag-of-any-shape.md).

## Sources

- C. Batty, F. Bertails, R. Bridson, *A fast variational framework for accurate solid-fluid coupling*, 2007 ([PDF](https://cs.uwaterloo.ca/~c2batty/papers/Batty07.pdf)) : introduction, §2 et §3 lus.
- M. B. Kramer et al., *Highly Accurate Experimental Heave Decay Tests with a Floating Sphere*, Energies 14 (2), 269, 2021 ([article et données](https://www.mdpi.com/1996-1073/14/2/269), licence CC BY) : conditions, mesures et résultats des codes comparés, relevés dans les fichiers de données.
- Masse ajoutée d'une sphère en milieu illimité, `½ ρ V` : voir [poussée et masse ajoutée](../mechanics/buoyancy.md).
