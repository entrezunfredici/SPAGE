# Air chauffé et convection naturelle

**Objectif.** Calculer un gaz lent (ou un liquide) dont la température varie : l'air chaud monte, l'air froid descend, la chaleur est emportée et conduite. S'ajoute à l'[écoulement incompressible](incompressible-flow.md), dont la grille, la pression et le schéma en temps sont repris.

## Équations et unités

```text
∂u/∂t + ∇·(u u) = −∇p / ρ₀ + ν ∇²u + (1 − β (T − T₀)) g
∇·u = 0
∂T/∂t + ∇·(u T) = κ ∇²T + q / (ρ₀ c)
```

| Symbole | Grandeur | Unité |
| --- | --- | --- |
| `T`, `T₀` | Température, température de référence où `ρ = ρ₀` | K |
| `β` | Dilatation volumique ; `1/T₀` pour un gaz parfait | 1/K |
| `k`, `κ = k / (ρ₀ c)` | Conductivité, diffusivité thermique | W/(m·K), m²/s |
| `c` | Chaleur massique à pression constante | J/(kg·K) |
| `q` | Puissance de chauffe | W/m³ |
| `Ra = g β ΔT L³ / (ν κ)` | Nombre de Rayleigh | — |
| `Pr = ν / κ` | Nombre de Prandtl, 0,71 pour l'air | — |
| `Nu` | Chaleur transmise, rapportée à la conduction seule | — |

## Hypothèses et limites

- **Boussinesq** — la masse volumique ne varie que dans le poids. Demande `β |T − T₀|` petit devant 1 : environ 30 K dans l'air (Gray et Giorgini 1976, valeur rapportée par une revue, article non lu). **Ni flamme, ni fumée d'incendie, ni montgolfière chaude.** Rien n'avertit quand on en sort. Au-delà : [gaz dilatable](air-and-bodies.md).
- Pas de compression : ni son, ni choc, ni gaz sous pression, ni échauffement par compression.
- Le gaz remplit toute la boîte, sans entrée ni sortie. Corps plongés : [fiche](air-and-bodies.md).
- Ni rayonnement, ni humidité. L'échauffement par frottement est négligé.
- Propriétés uniformes.

## Conditions aux limites

Chaque paroi est isolante, tenue à une température, ou reçoit un flux (`ThermalWall`). La chaleur traverse la paroi par conduction seule.

## Méthode numérique

- `T` est au centre des mailles. La poussée sur une face prend la moyenne des deux mailles : avec le transport centré, ce que gagne l'énergie cinétique est exactement ce que perd l'énergie potentielle.
- Même Runge-Kutta d'ordre 3 pour `u` et `T`.
- **Transport centré** par défaut : ordre 2, aucune diffusion ajoutée, mais des oscillations près d'un front que la maille ne résout pas.
- **Transport borné** (`Heat::bounded`), en option : décentré amont avec le limiteur de Koren, `ψ(θ) = max(0, min(1, 1/3 + θ/6, θ))`. Ni maximum ni minimum créé si `dt ≤ 1 / (2 A + D)` ; pas refusé au-delà. La vitesse retenue est celle du début du pas.
- **Tourbillons de sous-maille** (`Flow::with_subgrid`), en option : Smagorinsky, `ν_t = (C Δ)² |S|`, `Δ = ∛(h₁ h₂ h₃)`, et `κ_t = ν_t / Pr_t`. `C ≈ 0,17` (Lilly). Nul contre les parois : le frottement et la chaleur échangés avec une paroi sont **sous-estimés** quand la couche limite est plus fine que la maille. L'écriture du terme est vérifiée ; le modèle est comparé à un [panache mesuré](air-and-bodies.md).
- **Stabilité** — critère de l'écoulement incompressible, avec la plus grande des diffusions et la pulsation des ondes internes `√(g β |∇T|)` ajoutée à l'advection. Écriture propre au projet, non démontrée pour les équations complètes.

**Coût mesuré** (26 décembre 2026, Ryzen 7 5800H, 6 fils, Docker non vérifié) : boîte de 16 × 16 × 24 mailles sans corps, options comprises : 10 s simulées en 4,4 s ; 20 × 20 × 30 : en 13,8 s.

**Cas de référence** — voir « Air et chaleur » dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `crates/physics-fluids` (`heat.rs`, `subgrid.rs`, `flow.rs`). Implémenté et vérifié. Décision : [ADR 0034](../../../design/adr/0034-slow-warm-air.md).

## Sources

- G. de Vahl Davis, *Natural convection of air in a square cavity: a bench mark numerical solution*, Int. J. Numer. Methods Fluids 3, 1983, p. 249-264 ([copie](https://elearning.univ-bejaia.dz/mod/resource/view.php?id=71697)) : énoncé et tableaux lus sur une numérisation ; valeurs recoupées avec une citation dans [arXiv 1412.2866](https://arxiv.org/pdf/1412.2866), vue en extrait.
- [arXiv nlin/0302057](https://arxiv.org/pdf/nlin/0302057), §C lu : `Ra_c ≈ 1707,76`, nombre d'onde `3,117`, indépendants de `Pr`.
- A. Barletta, [arXiv 2206.03046](https://arxiv.org/pdf/2206.03046) : hypothèses de Boussinesq, lues en partie.
- [arXiv 1610.00228](https://arxiv.org/pdf/1610.00228), introduction lue : limiteur de Koren et condition de positivité. La borne en trois dimensions est déduite ici.
- R. Stoll, [cours de LES](https://pubweb.eng.utah.edu/~rstoll/LES/Lectures/LecturesArchive/Lecture14.pdf), université d'Utah, parcouru : modèle de Smagorinsky, `C ≈ 0,17`.
- Prandtl turbulent `1/3` de la scène `air` : repris d'un modèle de fumée du [service forestier des États-Unis](https://research.fs.usda.gov/download/treesearch/47374.pdf), **vu en extrait de recherche seulement**. Propriétés de l'air à 20 °C : valeurs usuelles, non sourcées.
- Non consultés : Smagorinsky (1963), Koren (1993), Gray et Giorgini (1976).
