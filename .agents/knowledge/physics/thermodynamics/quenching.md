# Trempe : l'eau qui bout sur un corps chaud

**Objectif.** Donner à un corps brûlant plongé dans l'eau ([liquide qui bout](boiling-liquid.md)) la bonne vitesse de refroidissement. La conduction à travers une maille la sous-estime beaucoup. Premier usage : les boules chaudes de la scène `ebullition`.

## Équations

`ΔT` : écart (K) entre la surface du corps et l'ébullition ; `q` : flux (W/m²). Indices `l` : eau, `v` : vapeur.

- **Bulles** (Rohsenow) — `q = μ_l L √(g Δρ/σ) [c_l ΔT / (C L Pr_l)]³`, avec `C = 0,013` entre l'eau et le métal. `L` : chaleur d'ébullition (J/kg), `σ` : tension de surface (N/m), `μ` : viscosité (Pa·s), `Pr` : nombre de Prandtl.
- **Flux critique** (Zuber) — `q = 0,131 L √ρ_v (σ g Δρ)^¼`, soit `1,10 MW/m²` pour l'eau. Au-delà, la vapeur isole la surface.
- **Film de vapeur** (Liu et Theofanous, eau bouillante immobile) — `q = 0,64 k_v ΔT/d (Ar/Sp)^¼`, `Ar = g (ρ_l − ρ_v) ρ_v d³/μ_v²`, `Sp = c_v ΔT/(L' Pr_v)`, `L' = L + ½ c_v ΔT`. `d` : diamètre (m), `k_v` : conductivité de la vapeur (W/(m·K)) à la température moyenne du film. S'y ajoute le rayonnement `0,8 σ_SB (T⁴ − T_e⁴)`.
- **Fin du film** — `ΔT = 130 + 10 s`, au plus `200 K`, dans une eau plus froide que l'ébullition de `s` K. Ajusté ici sur les deux températures de Brissot et al.
- **Transition** — entre la fin du film et le flux critique, une droite entre les logarithmes. C'est un choix, pas une loi mesurée.
- **Dans le corps** — la surface est plus froide que la moyenne : `q = 5 k/R (T_moyenne − T_surface)`, régime établi d'une boule, avec `R` trois fois le volume sur l'aire.

## Méthode

À chaque pas, flux × aire × part mouillée, réparti sur les mailles au contact ; ce que perd le corps, l'eau le gagne. Remplace la conduction quand il donne plus. Un corps perd au plus la moitié de son écart par pas. Plusieurs températures de surface sont parfois possibles : la plus chaude est retenue, celle d'un corps qui refroidit.

## Hypothèses et limites

- Eau près d'une atmosphère et **près de l'ébullition** : dans une eau bien plus froide, le vrai film échange davantage.
- Eau immobile : une pièce qui file refroidit plus vite en vrai.
- **La fin de la trempe est trop lente** : la transition est celle d'un régime établi, alors que l'eau remouille en un éclair une surface qui refroidit.
- Toute la surface est dans le même régime. En vrai, le film cède souvent par un bout.
- Un assemblage compte l'aire de ses faces jointes.
- Hors de l'eau, une pièce chauffée du bac à sable garde sa température.

## Vérification

`crates/physics-fluids/tests/quench.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Trempe ».

## Sources

- [Liu et Theofanous, DOE/ER/12933-3 (1996)](https://www.osti.gov/servlets/purl/764210) : film (équation 6.2), émissivité de l'acier oxydé, mesures sur des boules.
- [Zuber et Tribus, rapport 58-5, université de Californie](https://www.osti.gov/servlets/purl/4332326) : flux critique.
- [Brissot et al., *Fluids* 10, 162 (2025)](https://doi.org/10.3390/fluids10070162) : bille de nickel, durée du film, température de fin.
- IAPWS [R12-08](https://iapws.org/documents/release/viscosity) et [R15-11](https://iapws.org/documents/release/ThCond) : viscosité et conductivité de la vapeur peu dense.
- **De mémoire** : la forme de Rohsenow, `C = 0,013` (l'original n'a pas pu être ouvert), les propriétés de l'eau à 100 °C et `c_v = 2060 J/(kg·K)`.

**Module** — `crates/physics-fluids` (`quench.rs`, `melt.rs`, `body.rs`). Décision : [ADR 0037](../../../design/adr/0037-melting-bodies-and-boiling.md).
