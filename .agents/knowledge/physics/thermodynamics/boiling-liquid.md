# Liquide qui bout

**Objectif.** Faire bouillir le liquide à surface libre qui porte sa chaleur ([fiche](melting-liquid.md)) : bulles, brassage, niveau qui baisse. Premier usage : la scène `ebullition`.

## Équations

- **Température d'ébullition** — `1/T = 1/T₀ − (R/L) ln(p/p₀)` : `p` pression (Pa), `T₀` température d'ébullition sous `p₀`, `L` chaleur d'ébullition (J/kg), `R` constante de la vapeur (J/(kg·K)). C'est Clausius-Clapeyron, avec `L` constante et une vapeur parfaite.
- **Pression** — celle de la profondeur sous le niveau moyen, `p₀ + ρ g d`. Les vagues et le mouvement n'y changent rien.
- **Changement d'état** — au-delà de l'énergie `h_s` du liquide à cette température, l'excès devient de la vapeur : `Δm = m (h − h_s)/L`. Sous `h_s`, la vapeur présente se condense de la même façon.
- **Montée des bulles** — `V = √2 (σ g (ρ − ρ_v)/ρ²)^¼` (m/s) par rapport au mélange (régime agité d'Ishii) : `σ` tension de surface (N/m), `ρ_v` masse volumique de la vapeur. Par rapport au liquide de la grille, `V/(1 − α)`, où `α` est la part de volume en vapeur.
- **Brassage** — le poids du liquide est multiplié par `1 − α − β (T − T₀)`, avec `β` la dilatation (1/K) (Boussinesq).
- **Sortie** — la vapeur arrivée à la surface quitte le liquide avec sa chaleur `L`, et le niveau baisse.

## Méthode

Après la conduction, à chaque pas : transport de la vapeur, décentré vers l'amont, en sous-pas si elle va trop vite ; équilibre maille par maille ; retrait de la vapeur sortie. Masse et chaleur se conservent : la vapeur compte dans la masse du liquide jusqu'à sa sortie. Avec des corps, ce retrait se fait au pas suivant.

## Hypothèses et limites

- **Peu de vapeur** : le liquide ne gonfle pas, et `α` est borné à `0,5` pour le mouvement.
- Équilibre immédiat : ni surchauffe avant la première bulle, ni sites de nucléation, ni taille de bulle.
- Sur un corps plus chaud que l'eau, l'échange suit une [courbe d'ébullition](quenching.md) avec `with_quench`. Sans elle, il se fait par conduction à travers une maille : beaucoup trop lent.
- Pas de film de vapeur isolant sur un fond trop chaud. En vrai, il apparaît vers 1100 kW/m² pour l'eau ([flux critique](quenching.md)) ; la scène s'arrête à 200.
- Pas d'évaporation sous la température d'ébullition, ni de vapeur au-dessus de la surface.
- Une bulle traverse un corps au lieu de le contourner.
- Convient près de la pression de référence : `0,18 K` d'écart sous 9 m d'eau.

## Eau de la scène

`958,4 kg/m³`, `2,8·10⁻⁴ Pa·s`, `0,68 W/(m·K)`, `0,0589 N/m`, `7,5·10⁻⁴ 1/K` : valeurs usuelles à 100 °C, écrites de mémoire. Température et chaleur d'ébullition : [états de la matière](states-of-matter.md).

## Vérification

Tests : `crates/physics-fluids/tests/boil.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Ébullition d'un bassin ».

## Sources

- [Kataoka et Ishii, NUREG/CR-4657 (ANL-86-29), 1986](https://www.osti.gov/servlets/purl/5349033) : modèle à dérive, équations 15, 19 et 22. Il s'accorde aux mesures dans un bassin pour un faible débit de vapeur. Le facteur `√2` est illisible dans la numérisation : **repris de mémoire**. Le facteur `C₀ ≈ 1,2` de l'article vient du profil de vitesse, que la grille calcule : il vaut 1 ici.

**Module** — `crates/physics-fluids` (`boil.rs`), `crates/physics-thermal` (`vaporization.rs`). Décision : [ADR 0037](../../../design/adr/0037-melting-bodies-and-boiling.md).
