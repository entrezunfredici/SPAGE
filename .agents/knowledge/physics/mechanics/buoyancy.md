# Poussée d'Archimède, flottaison et masse ajoutée

**Objectif.** Représenter l'action d'un fluide au repos sur un corps immergé ou flottant : la poussée due à la gravité, et le fluide entraîné quand le corps accélère.

## Équations et unités

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `ρ_f` | Masse volumique du fluide | kg/m³ |
| `V` | Volume immergé | m³ |
| `g` | Champ de gravité (vecteur), d'intensité `g` | m/s² |
| `m` | Masse du corps | kg |
| `R` | Rayon de la sphère | m |
| `h` | Hauteur de la surface au-dessus du bas de la sphère | m |
| `m_a` | Masse ajoutée | kg |

**Corps entièrement immergé** (`Buoyancy`) — la force est égale et opposée au poids du fluide déplacé :

```text
F = -ρ_f V g
U = ρ_f V g · r
```

**Sphère flottante** (`FloatingSphere`) — surface plane `z = z_s`, `g` vers `-z`, position = centre de la sphère :

```text
h = max(0, z_s - (z - R))
V(h) = π h² (3R - h) / 3          pour h ≤ 2R   (calotte sphérique)
V(h) = 4π R³ / 3                  au-delà
F_z = ρ_f g V(h)
U(h) = ρ_f g π h³ (4R - h) / 12   pour h ≤ 2R
U(h) = ρ_f g (4π R³ / 3) (h - R)  au-delà
```

`U` est l'intégrale de la poussée par rapport à `h`. À l'équilibre, `V(h)/V_sphère = ρ_corps/ρ_f`. À demi-densité, le centre est à la surface et les petites oscillations **de ce modèle** ont `ω² = 3g / (2R)`.

**Masse ajoutée d'une sphère** (`SphereAddedMass`) :

```text
m_a = ½ ρ_f V
(m + m_a) a = ΣF
```

Le poids reste `m g` : seule l'inertie augmente. Les vitesses limites sont inchangées. Une sphère très légère lâchée au repos accélère d'un peu moins de `2g` au lieu de plusieurs centaines de `g`.

## Hypothèses et limites

- Fluide au repos, incompressible, de densité uniforme ; gravité uniforme. Pas de moment (particule).
- `Buoyancy` suppose le corps **toujours** entièrement immergé. Le champ `g` doit être celui de la gravité ; le moteur ne le vérifie pas.
- `FloatingSphere` : surface calme et horizontale ; ni vagues, ni tension superficielle (qui compte pour les petits objets).
- `m_a = ½ ρ_f V` vient de la théorie des écoulements potentiels pour une sphère en fluide illimité. Elle **n'est pas valable près d'une surface** : ne pas l'associer à `FloatingSphere`.
- **La flottaison n'a ni masse ajoutée ni amortissement.** La période réelle d'une sphère flottante diffère de celle du modèle, et son oscillation s'amortirait. [`SphereDrag`](drag.md) suppose une immersion totale : ne pas l'utiliser pour amortir la flottaison.
- Pour une flottaison calculée avec ses vagues et sa masse ajoutée, voir [corps dans un liquide](../fluid-dynamics/floating-bodies.md) ; ne pas y ajouter ces lois.
- Les forces d'histoire de l'écoulement ne sont pas modélisées.
- Le moteur refuse d'associer immersion totale et surface libre. Le volume et le rayon sont lus dans la forme du corps.

## Méthode numérique

[Euler semi-implicite](../numerical-methods/time-integration.md). Pour la flottaison, `ω h < 2` près de l'équilibre. Avec traînée et masse ajoutée, le temps de réponse visqueux d'une sphère est `(m + m_a) / (3π μ d)` : environ 0.3 ms pour une bulle de 0.1 mm.

Les valeurs et seuils sont dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `physics-dynamics`, `buoyancy.rs` et `added_mass.rs`. Implémenté.

**Sources**

- OpenStax, *University Physics, Volume 1*, [14.4 Archimedes' Principle and Buoyancy](https://openstax.org/books/university-physics-volume-1/pages/14-4-archimedes-principle-and-buoyancy).
- Wolfram MathWorld, [Spherical Cap](https://mathworld.wolfram.com/SphericalCap.html), équation 6.
- A. H. Techet, MIT, cours 2.016 *Hydrodynamics*, [lecture 6 « Added Mass »](https://ocw.mit.edu/courses/2-016-hydrodynamics-13-012-fall-2005/2005reading6.pdf), équations 6.4 et 6.14.

L'intégrale `U(h)` et la pulsation `ω` sont dérivées ici des équations ci-dessus et vérifiées numériquement.
