# États de la matière selon la température et la pression

**Objectif.** Dire si une substance pure est solide, liquide, gazeuse ou supercritique à `(T, p)`, et combien de chaleur demande un changement d'état. Équilibre seulement : ni mouvement, ni forme, ni volume.

## Équations

- **État** — les courbes d'équilibre partagent le plan `(T, p)` : fusion `T_f(p)`, ébullition `T_e(p)`, sublimation `T_s(p)`. Elles se rejoignent au point triple ; l'ébullition finit au point critique. Au-delà, le fluide est dit supercritique si `p ≥ p_c`, gaz sinon.
- **Eau** — fusion et sublimation : IAPWS R14-08 ; ébullition : IAPWS R7-97, équation 30.
- **CO₂** — fusion, sublimation et ébullition : Span et Wagner (1996).
- **Fer, aluminium, cuivre** — Clausius-Clapeyron, `d ln p / dT = L / (R T²)`, intégré avec `L` linéaire en `T` ; points de départ des tables JANAF.
- **Enthalpie massique** `h` (J/kg), nulle pour le solide au point triple. À pression fixée : `h` croît de `c dT` dans un état, et de la chaleur latente, à température constante, pendant un changement d'état. La part transformée est la part de cette chaleur reçue.
- **Chaleur de fusion** — `L_f(T) = L_f(T_t) + (c_l − c_s)(T − T_t)`.
- **Chaleur d'ébullition** — eau et CO₂ : `L(T) = L(T₁) ((T_c − T)/(T_c − T₁))ⁿ` (loi de Watson), nulle au point critique ; `n = 0,3275` et `0,3983`, ajustés ici. Métaux : linéaire en `T`.

Symboles : `T` température (K), `p` pression (Pa), `R` constante des gaz (J/(mol·K)), `c_s`, `c_l` chaleurs massiques du solide et du liquide (J/(kg·K)), indices `t` et `c` pour les points triple et critique.

## Hypothèses et limites

- Équilibre immédiat : ni surfusion, ni retard à l'ébullition, ni vitesse de transformation.
- Une chaleur massique constante par état ; vapeur parfaite dans l'énergie. Erreur forte près du point critique.
- `h` ne dépend de `p` que par la position des changements d'état.
- Glaces Ih, III, V, VI et VII confondues en un solide ; pas de structures du fer.
- Domaines : eau jusqu'à 20 GPa environ, CO₂ jusqu'à 270 K sur sa fusion, métaux jusqu'à 10 MPa avec une fusion indépendante de la pression. Au-delà : `OutOfRange`.
- Substances pures. Un mélange, comme une roche, fond entre deux températures : `Melting`, part de liquide linéaire entre les deux.
- Aucun volume massique fourni. Ni réaction, ni dissociation, ni combustion.

## Vérification

Tests : `crates/physics-thermal/tests/states.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « États de la matière ».

## Sources

Ouvertes et lues pour les valeurs employées :

- [IAPWS R14-08, fusion et sublimation de la glace](https://iapws.org/documents/release/MeltSub)
- [IAPWS R7-97, propriétés de l'eau](https://iapws.org/technical-guidance/release/IF97-Rev)
- [IAPWS R10-06, glace Ih](https://iapws.org/technical-guidance/release/Ice-2009)
- [Span et Wagner, CO₂, 1996](https://srd.nist.gov/jpcrdreprint/1.555991.pdf)
- [Tables NIST-JANAF](https://janaf.nist.gov/tables/Fe-008.html) (fer, aluminium, cuivre)

Sans source ouverte : chaleurs massiques du CO₂ solide et gazeux ; loi de Watson citée de mémoire. Les chaleurs massiques moyennes de l'eau et des métaux sont des moyennes choisies ici.

**Module** — `crates/physics-thermal` (`substance.rs`, `curves.rs`, `melting.rs`). Décision : [ADR 0036](../../../design/adr/0036-states-of-matter.md).
