# Liquide à surface libre

**Objectif.** Calculer les vagues, les chutes et les éclaboussures d'un liquide entouré de vide (jalon F2).

## Équations et unités

```text
∂u/∂t + (u·∇) u = −∇p / ρ + g      dans le liquide
∇·u = 0
∂C/∂t + ∇·(C u) = 0
p = 0                              à la surface
```

| Symbole | Grandeur | Unité |
| --- | --- | --- |
| `u` | Vitesse | m/s |
| `p` | Pression, relative à celle du vide ou de l'air | Pa |
| `ρ` | Masse volumique, constante | kg/m³ |
| `g` | Pesanteur, uniforme et constante | m/s² |
| `C` | Part de liquide dans une maille, de 0 à 1 | — |
| `h` | Côté d'une maille | m |

## Hypothèses et limites

- **Pas de viscosité** : le liquide glisse sur les parois et rien n'amortit une vague, sauf le schéma. Convient à l'eau en mouvement rapide à partir de quelques centimètres, pas au miel ni à la lave.
- Pas de tension de surface : gouttes et rides de quelques millimètres sont fausses.
- **L'air est ignoré** : une bulle enfermée se referme au lieu de résister.
- Une nappe plus mince qu'une demi-maille ne sent pas la pression : elle glisse sans s'étaler. Une goutte plus petite suit sa chute libre.
- Boîte fermée ou périodique, parois immobiles, ni objet plongé (F3), ni entrée ou sortie de liquide, ni turbulence.
- Une surface qui se referme ou se divise le fait à l'échelle de la maille, pas selon une loi physique.

## Conditions initiales et aux limites

La part de liquide vient de `Grid::fractions`, à partir d'une distance à la surface. La vitesse initiale est quelconque ; sa divergence est retirée. Une paroi reflète la surface : l'angle de contact est droit.

## Méthode numérique

Grille décalée de [F1](incompressible-flow.md), une seule phase. Approche de Malan et al. : fraction de volume, pression imposée à la surface, vitesse prolongée dans le vide.

- **Surface** — dans chaque maille, un plan laisse exactement la part `C` de liquide. Sa direction vient de différences centrées de colonnes, ou de la formule de Youngs.
- **Transport** — un axe après l'autre, par volumes géométriques, avec le terme de compression de Weymouth et Yue. Celui-ci est appliqué aux mailles sous pression, où la divergence est nulle : le volume total est donc conservé à la tolérance de la pression près, sans rien écrêter. `C` reste entre 0 et 1 tant qu'il entre au plus une demi-maille de liquide ou de vide entre deux choix de ces mailles ; ce choix et cette borne sont propres au projet.
- **Pression** — résolue dans les mailles pleines à plus de moitié. Vers une voisine vide, la surface est à la distance `θ h` du centre et le gradient vaut `−p / (θ h)` (« fluide fantôme », matrice symétrique ; Gibou et al.). `θ` vient de la hauteur de la colonne : exact pour un niveau horizontal. Gradient conjugué avec Cholesky incomplet, arrêté quand l'erreur de volume par maille et par pas est sous `1e-11`.
- **Vitesse dans le vide** — prolongée par des droites sur deux mailles. Un prolongement constant, essayé d'abord, réduisait l'ordre à 1.
- **Temps** — demi-déplacement de la surface, mise à jour de la vitesse, demi-déplacement. La vitesse utilise un Runge-Kutta d'ordre 2 avec projection à chaque étage. L'advection est d'ordre 2 en amont, limitée (limiteur MC), sous forme non conservative : une vitesse uniforme reste exacte, mais la quantité de mouvement n'est pas conservée par construction.
- **Pas** — choisi par `advance` : au plus une demi-maille de liquide entrant par maille, et `dt ≤ 0,5 √(h / g)` pour les vagues de la taille d'une maille (estimation, pas une démonstration). Un choc qui accélère trop le liquide fait refaire le pas, deux fois plus court.

**Coût mesuré** (25 décembre 2026, Ryzen 7 5800H, release, Docker actif, un passage) : 40 ms par pas en 32³ et 335 ms en 64³ avec 8 fils ; 73 et 643 ms avec un seul. En 64³, une seconde d'effondrement demande plusieurs centaines de pas : loin du temps réel. En 32³, le temps se partage entre la surface, le prolongement et la pression.

**Cas de référence** — voir « Surface libre » dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `crates/physics-fluids` (`FreeSurfaceFlow`). Implémenté et vérifié ; ni affichage, ni couplage avec les corps. Décision : [ADR 0030](../../../design/adr/0030-volume-of-fluid-for-free-surfaces.md).

## Sources

- L. C. Malan et al., *Direct Numerical Simulations of pore competition in idealized micro-spall using the VOF method*, [arXiv 1711.04561](https://arxiv.org/pdf/1711.04561) : §2 et §3 lus (surface libre à une phase, pression, prolongement).
- *PArallel, Robust, Interface Simulator (PARIS)*, [arXiv 2012.11744](https://arxiv.org/pdf/2012.11744) : §3.5 et §3.6.2 lus (reconstruction, transport, hauteurs).
- C. Batty, F. Bertails, R. Bridson, *A fast variational framework for accurate solid-fluid coupling*, 2007 ([PDF](https://cs.uwaterloo.ca/~c2batty/papers/Batty07.pdf)) : introduction, §2 et début du §3 lus ; utile surtout pour F3.
- J. C. Martin, W. J. Moyce, *An experimental study of the collapse of liquid columns on a rigid horizontal plane*, Phil. Trans. R. Soc. A 244, 1952, p. 312-324 ([PDF](https://www.math.ntu.edu.tw/~shyue/orch08/benchmarks/lowmach/broken-dam/91519.pdf)) : lu, tableaux 1 et 2 relevés sur l'image des pages.
- Non consultés : Weymouth et Yue (2010) et Gibou et al. (2002), connus par les articles ci-dessus ; Scardovelli et Zaleski (2000), dont la formule de volume est contrôlée par un échantillonnage ; Longuet-Higgins (1972) pour l'ellipse, solution obtenue ici en la reportant dans les équations ; relation de dispersion `ω² = g k tanh(k H)`, classique, sans manuel relu.
