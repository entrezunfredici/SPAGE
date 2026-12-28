# Deux principes, transformations et machines thermiques

**Objectif.** Suivre l'énergie et l'entropie d'un gaz enfermé, d'une substance qui change d'état ou d'une machine entre deux thermostats, et refuser ce que les principes interdisent. Module : `crates/physics-thermal` (`gas.rs`, `cycle.rs`, `machine.rs`, `contact.rs`, entropie dans `substance.rs`) ; scène `machine` du bac à sable. Décision : [ADR 0041](../../../design/adr/0041-two-laws-and-heat-engines.md).

## Convention

Ce que le système **reçoit** est positif : travail `W` (J), chaleur `Q` (J). Un moteur a donc `W < 0`.

## Les deux principes

- **Premier** — `ΔU = W + Q` : l'énergie se conserve. Sur un tour, `W + Q_c + Q_f = 0`.
- **Second** — `ΔS = Q/T + S_créée`, avec `S_créée ≥ 0` et `T` la température du thermostat qui donne la chaleur. Sur un tour, `S_créée = −Q_c/T_c − Q_f/T_f`.

`Balance::check` rend l'entropie créée ou le principe violé.

## Gaz parfait

`p V = m r T` ; `U = m c_v T` ; `H = m c_p T` ; `c_p − c_v = r` ; `γ = c_p/c_v` ; `S = m (c_p ln(T/T₀) − r ln(p/p₀))`, nulle à 0 °C et 1 bar ; `F = U − TS` ; `G = H − TS`.

| Transformation | Constant | Travail reçu | Chaleur reçue |
| --- | --- | --- | --- |
| Isochore | `V` | 0 | `m c_v ΔT` |
| Isobare | `p` | `−p ΔV` | `m c_p ΔT` |
| Isotherme | `T` | `−m r T ln(V₂/V₁)` | l'opposé du travail |
| Adiabatique lente | `p V^γ`, `S` | `ΔU` | 0 |
| Polytropique | `p Vⁿ` | `Δ(pV)/(n − 1)` | `m c_v (n − γ)/(n − 1) ΔT` |
| Détente de Joule | `T` | 0 | 0 ; crée `m r ln(V₂/V₁)` |
| Brusque, pression du dehors `p_e` | — | `−p_e ΔV` | 0 ; crée de l'entropie |

Les cinq premières sont réversibles pour le gaz et ont un chemin (`Change::state`) ; les deux dernières n'en ont pas.

## Machines

Rendement d'un moteur `−W/Q_c`, au plus `1 − T_f/T_c`. Réfrigérateur `Q_f/W`, au plus `T_f/(T_c − T_f)`. Pompe à chaleur `−Q_c/W`, au plus `T_c/(T_c − T_f)`.

| Cycle | Rendement idéal |
| --- | --- |
| Carnot, Stirling avec régénérateur parfait | `1 − T_f/T_c` |
| Otto, rapport de volumes `r` | `1 − r^(1−γ)` |
| Diesel, rapport `r`, chauffage jusqu'à `c` fois le petit volume | `1 − r^(1−γ) (c^γ − 1)/(γ (c − 1))` |
| Brayton, rapport de pressions `π` | `1 − π^(1/γ − 1)` |

`Cycle::thermostats` donne les thermostats les plus proches qui permettent le cycle. L'entropie créée vaut alors le travail perdu face à Carnot, divisé par `T_f`.

**Rankine** (`SteamCycle`) — chaudière, détente à entropie constante, condensation complète. Travail de la pompe négligé (0,1 % de la chaleur dans le cas testé).

## Substances et contact

- Entropie d'une substance : somme de `dh/T` à pression constante, `L/T` par changement d'état, nulle pour le solide au point triple.
- `Contact` : corps isolés, sans mélange ; énergie totale conservée, température commune, part transformée si elle tombe sur un changement d'état.

## Hypothèses et limites

- Gaz parfait à chaleurs massiques constantes : à 1 500 K, celle de l'air est plus grande d'environ 20 % (ordre de grandeur de mémoire).
- Cycles idéaux : ni frottement, ni fuite, ni durée. Un vrai moteur fait nettement moins.
- Ni gaz réel (van der Waals, détente de Joule-Thomson), ni entropie de mélange, ni machine reliée aux corps du moteur.
- Vapeur d'eau à chaleur massique constante : travail de la turbine 4,6 % trop faible dans le cas testé.
- Entropie comparée entre deux pressions : approchée pour une substance, car son énergie ne dépend de `p` que par les changements d'état.

## Scène `machine`

Un litre d'air à 1 bar au plus froid (300 K), thermostat chaud de 320 à 1 200 K. Le socle prend la couleur de l'échange. Pression et volume sont tracés en échelle logarithmique. Le mouvement est ralenti (2 s par étape) et le piston est un dessin.

## Vérification

Tests : `crates/physics-thermal/tests/principles.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Principes et machines ».

## Sources

- [OpenStax, University Physics 2, équations du chapitre 4](https://openstax.org/books/university-physics-volume-2/pages/4-key-equations) : Carnot, réfrigérateur, pompe à chaleur, entropie (lues par extraits).
- [MIT, moteurs d'Otto et de Brayton](https://www.ocw.mit.edu/ans7870/16/16.unified/thermoF03/chapter_5.htm) (lu par extraits).
- [Cycle de Rankine à 3 MPa, 350 °C et 75 kPa](https://people.utm.my/zalilah/wp-content/uploads/sites/863/2016/06/Chapter-10-Vapour-and-Combined-Power-Cycle.pdf) : exercice repris par plusieurs corrigés, valeurs lues par extraits de recherche.
- Écrites de mémoire, puis vérifiées par intégration numérique ou par les bilans : transformations du gaz, cycles Diesel et Stirling.
