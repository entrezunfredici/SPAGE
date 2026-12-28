# Réactions chimiques

**Objectif.** Chaleur d'une réaction, gaz qu'elle laisse, température et pression atteintes, vitesse d'une réaction simple. Module : `crates/physics-chemistry` ([ADR 0038](../../../design/adr/0038-fire-explosions-and-chemistry.md)).

## Équations

Unités SI ; gaz parfaits ; pression de référence `P° = 1 atm`.

- Propriétés d'une espèce : `cp/R = a₁ + a₂T + a₃T² + a₄T³ + a₅T⁴` ; enthalpie `H` (chaleur de formation comprise) et entropie `S°` par intégration.
- Réaction `Σ νᵢ Aᵢ = 0` : atomes conservés, chaleur dégagée `−Σ νᵢ Hᵢ(T)`, constante d'équilibre `K = exp(−Σ νᵢ Gᵢ / RT)`.
- Équilibre : moles `nᵢ` qui rendent minimale l'enthalpie libre `Σ nᵢ (Gᵢ + RT ln(nᵢ P / n P°))`, atomes fixés (Gordon et McBride).
- Flamme sans perte : enthalpie conservée à pression constante ; énergie interne conservée en vase clos.
- Vitesse : `k = A Tᵇ exp(−E/RT)`, produit des concentrations, Euler implicite sur les avancements.

## Hypothèses et limites

- Équilibre limité à N₂, O₂, CO₂, CO, H₂O, H₂, OH, H, O et NO : ni suie, ni combustible restant. Un mélange très riche sort du modèle.
- L'essence est de l'isooctane, le pétrole du dodécane.
- Ions, métaux et piles : voir [l'oxydoréduction](redox.md).
- Les espèces sont une liste fermée. Seules les combustions servent dans le bac à sable ; les vitesses d'Arrhenius ne pilotent pas encore le feu.

## Vérification

`crates/physics-chemistry/tests/reactions.rs` : [cas de référence](../../../validation/reference-cases.md).

## Sources

- S. Gordon, B. J. McBride, NASA RP-1311 (1994) : méthode d'équilibre.
- Coefficients : GRI-Mech 3.0 ; B. J. McBride, S. Gordon, M. A. Reno, NASA TM-4513 (1993) ; mécanisme du n-dodécane de Wang et al. (2014). Lus dans les fichiers distribués avec Cantera 3.2, qui a aussi servi de calcul indépendant.
