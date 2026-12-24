# Ondes linéaires scalaires

**Objectif.** Propager une onde de petite amplitude dans un milieu quelconque : vitesse, réflexion, réfraction, atténuation. Un seul solveur sert de base au son, à la lumière, aux ondes électromagnétiques et aux vagues longues.

## Équation et unités

```text
a (∂²u/∂t² + γ ∂u/∂t) = ∇·(b ∇u) + s
c = √(b / a)
```

| Symbole | Grandeur | Unité |
| --- | --- | --- |
| `u` | Grandeur qui se propage | selon l'onde |
| `a`, `b` | Inertie et raideur du milieu, strictement positives, variables dans l'espace | `b / a` en m²/s² |
| `c` | Vitesse de propagation | m/s |
| `γ` | Amortissement ; une onde libre décroît en `exp(−γ t / 2)` | 1/s |
| `s` | Source répartie ; `Source::strength` est son intégrale sur l'espace | unité de `a u / s²` |

| Onde | `u` | `a` | `b` | `c` |
| --- | --- | --- | --- | --- |
| Corde | déplacement (m) | masse linéique `μ` | tension `T` | `√(T/μ)` |
| Son dans un fluide au repos | surpression (Pa) | `1 / (ρ c²)` | `1 / ρ` | `c` |
| Électromagnétique, 1D ou 2D, champ `E` perpendiculaire au plan | `E` (V/m) | `εr / c₀²` | `1 / μr` | `c₀ / √(εr μr)` |
| Vagues longues, 1D ou 2D | élévation (m) | `1` | `g H` | `√(g H)` |

À un saut de milieu, `u` et `b ∂u/∂n` sont continus. Pour le son, avec `Z = ρ c` : `R = (Z₂ − Z₁)/(Z₂ + Z₁)`, `T = 2 Z₂/(Z₂ + Z₁)`.

## Hypothèses et limites

- Petites amplitudes : ni onde de choc, ni déferlement, ni saturation.
- Milieu immobile et isotrope ; `a`, `b`, `γ` ne dépendent ni du temps ni de la fréquence. Pas de prisme ni d'arc-en-ciel (dispersion de la lumière).
- **Lumière** — une seule composante du champ : pas de polarisation, pas de 3D électromagnétique dans un milieu variable, qui demandent les équations de Maxwell. De plus, il faut plusieurs nœuds par longueur d'onde (`0,5 µm` pour la lumière visible) : ce solveur convient à l'optique ondulatoire à petite échelle, pas à l'éclairage d'une scène ([ADR 0005](../../../design/adr/0005-rendering-and-light.md)).
- **Vagues** — seulement si la longueur d'onde est grande devant la profondeur (tsunami, marée). La houle en eau profonde, dont la vitesse dépend de la longueur d'onde, n'est pas couverte.
- **Son** — pas d'écoulement moyen (vent, effet Doppler du milieu), pas d'absorption selon la fréquence.
- Aucun échange avec les corps rigides ou déformables.

## Conditions initiales et bords

`u` et `∂u/∂t` sont donnés à `t = 0`. Chaque face de la grille est :

- `Free` — `∂u/∂n = 0`, réflexion sans changement de signe ;
- `Fixed` — `u = 0`, réflexion avec changement de signe ;
- `Absorbing` — `∂u/∂t + c ∂u/∂n = 0`, exact en incidence normale. En arrivant avec un angle `θ` par rapport à la normale, l'équation donne une réflexion d'amplitude `(1 − cos θ)/(1 + cos θ)` : 17 % à 45° (calcul de cette fiche, non vérifié par un test).

## Méthode numérique

Différences finies sur une grille régulière, saute-mouton en temps, ordre 2 en espace et en temps.

- **Flux conservatif** — `b` entre deux nœuds est la moyenne harmonique, préférée quand le milieu saute. Un nœud de bord porte une demi-maille.
- **Amortissement et bords absorbants** — centrés en temps, donc implicites mais locaux : aucun système à résoudre. Le bord absorbant est un amortissement `2 c / dx` sur la demi-maille du bord. C'est la même condition que celle de Schneider, discrétisée autrement (écriture propre au projet) : l'écho décroît en `dx²`.
- **Stabilité** — `dt ≤ dx / (c √d)` en dimension `d` pour un milieu uniforme. En général, `Domain::max_time_step` majore la plus grande valeur propre `λ` de l'opérateur (cercles de Gershgorin) et impose `λ dt² ≤ 4`. Un pas plus grand est refusé.
- **Dispersion numérique** — `sin²(ω dt/2) = Σ (c dt/dx)² sin²(kᵢ dx/2)` : les ondes courtes vont trop lentement. À résoudre avec un nombre de nœuds par longueur d'onde suffisant ; l'erreur est nulle en 1D uniforme au pas limite.
- **Invariant** — `½ Σ (a u̇² + b |∇u|²)`, écrit à cheval sur deux instants, est conservé aux arrondis près sans perte. Ce n'est l'énergie physique que si `u` est un déplacement.

**Cas de référence** — voir « Ondes » dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `crates/physics-waves`. Implémenté et vérifié ; ni affichage, ni couplage.

## Sources

Consultées le 24 décembre 2026, aux passages indiqués :

- H. P. Langtangen et S. Linge, [*Finite difference methods for wave motion*](https://hplgit.github.io/fdm-book/doc/pub/wave/pdf/wave-4print.pdf) (chapitre de *Finite Difference Computing with PDEs*) : moyennes harmonique et arithmétique (éq. 46-47, § 7.3), stabilité à vitesse variable (éq. 51), dispersion et stabilité en 2D et 3D (éq. 96 à 99), vagues longues à profondeur variable (éq. 154).
- L. Demanet, [*Waves and Imaging*, MIT 18.325, chapitre 1](https://ocw.mit.edu/courses/18-325-topics-in-applied-mathematics-waves-and-imaging-fall-2015/42852dfe83c5197f19ce740818fb92a1_MIT18_325F15_Chapter1.pdf) : équations de l'acoustique (1.1-1.2), impédance, coefficients `R` et `T` (§ 1.2).
- J. B. Schneider, [*Understanding the FDTD Method*](https://eecs.wsu.edu/~schneidj/ufdtd/ufdtd.pdf), Washington State University : bord absorbant du premier ordre (éq. 6.13, § 6.3).

Non consultés : les articles d'origine de Mur et d'Engquist et Majda sur les bords absorbants. La réduction de Maxwell à une composante, l'onde sphérique d'une source ponctuelle et la borne de Gershgorin sont des résultats classiques écrits sans source ouverte ; les deux derniers sont contrôlés par les tests.
