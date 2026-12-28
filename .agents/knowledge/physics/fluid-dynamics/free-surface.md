# Liquide à surface libre

**Objectif.** Calculer les vagues, les chutes et les éclaboussures d'un liquide entouré de vide (jalon F2), épais ou non, avec ou sans tension de surface.

## Équations et unités

```text
∂u/∂t + (u·∇) u = −∇p / ρ + g + ∇·(2 μ D) / ρ      dans le liquide, D = (∇u + ∇uᵀ) / 2
∇·u = 0
∂C/∂t + ∇·(C u) = 0
−p n + 2 μ D n = −σ κ n             à la surface
```

| Symbole | Grandeur | Unité |
| --- | --- | --- |
| `u` | Vitesse | m/s |
| `p` | Pression, relative à celle du vide ou de l'air | Pa |
| `ρ` | Masse volumique, constante | kg/m³ |
| `g` | Pesanteur, uniforme et constante | m/s² |
| `C` | Part de liquide dans une maille, de 0 à 1 | — |
| `μ` | Viscosité dynamique, 0 par défaut | Pa·s |
| `σ` | Tension de surface, 0 par défaut | N/m |
| `κ` | Courbure, positive pour une goutte (`2/R` pour une boule) | 1/m |
| `n` | Normale vers le vide | — |
| `h` | Côté d'une maille | m |

## Hypothèses et limites

- **Viscosité** (`with_viscosity`) — uniforme et constante, sauf pour un liquide qui porte sa chaleur ([fiche](../thermodynamics/melting-liquid.md)). Le liquide adhère alors aux parois et aux corps. Utile si la grille voit les couches freinées (miel, lave) ; pour de l'eau à l'échelle du mètre, elles sont trop fines : liquide non visqueux et loi de traînée (`with_drag`).
- Sans elle, le liquide glisse sur les parois et rien n'amortit une vague, sauf le schéma.
- **Tension de surface** (`with_surface_tension`) — uniforme. Une goutte de moins de six mailles de rayon est mal résolue : son oscillation grandit au lieu de durer. Angle de contact droit sur les parois ; un corps n'est tiré que par la pression qu'elle crée, pas par sa ligne de contact.
- **L'air est ignoré** : une bulle enfermée se referme au lieu de résister.
- Une nappe plus mince qu'une demi-maille ne sent pas la pression : elle glisse sans s'étaler. Une goutte plus petite suit sa chute libre.
- Boîte fermée ou périodique, parois immobiles, ni entrée ou sortie de liquide, ni turbulence.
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
- **Fente** — entre un corps et une paroi ou un autre corps, la vitesse n'est prolongée que depuis des faces déjà calculées. Sinon, elle s'emballait (plus de 1000 m/s dans un cas de fonte).
- **Pas** — choisi par `advance` : au plus une demi-maille de liquide entrant par maille, et `dt ≤ 0,5 √(h / g)` pour les vagues de la taille d'une maille (estimation, pas une démonstration). Un choc qui accélère trop le liquide fait refaire le pas, deux fois plus court.

### Viscosité

Méthode de Batty et Bridson (2008), implicite. La vitesse minimise `∫ ρ/2 |u − u*|² + Δt ∫ μ D:D`, chaque terme compté selon la part de liquide autour de son point. L'absence de frottement à la surface en découle, et une rotation d'ensemble n'est pas freinée. Matrice assemblée une fois par pas, gradient conjugué.

- **Préconditionneur** — un balayage de Gauss-Seidel symétrique, plus une correction grossière : un mouvement rigide par bloc de 4³ mailles, corps compris. Une lave figée bouge par grands morceaux, que la diagonale seule mettait plus de 100 itérations à accorder. Dès 3 000 inconnues, le balayage se fait en 6 tranches indépendantes, partagées entre les fils : le résultat ne dépend pas du nombre de fils. Assemblage propre au projet.
- **Liquide des mailles de surface** — leur vitesse est prolongée à chaque pas, donc sans mémoire. Leur masse est reportée sur les faces voisines calculées ; sinon son poids manquerait au frottement de toute la couche. Règle propre au projet.
- **Corps** — une face dont le centre est dans un corps le suit ; une face plus proche qu'une maille lui est liée en raison inverse de sa distance. Propre au projet. Pondérer par la part couverte, essayé d'abord, donnait un tiers à la moitié du couple attendu.
- **Pression** — celle que demande le frottement est reprise du pas précédent et corrigée, avec le terme `−ν ∇·u` loin de la surface (forme dite rotationnelle). Sans reprise, la force sur une boule changeait de 16 % avec le pas ; avec ce terme jusqu'à la surface, un film devenait instable.
- **Ordre** — 2 en espace sur un film ; 1 en temps.

### Tension de surface

La pression `σ κ` est imposée à la place exacte de la surface, à la place de 0.

- **Courbure** — hauteurs de neuf colonnes le long de l'axe le plus proche de la normale (PARIS, équations 50 à 52). Là où elles manquent, paraboloïde ajusté aux morceaux de surface à moins de 2,5 mailles. Erreur maximale sur une boule : 10 % à 4 mailles de rayon, 3 % à 8 ; au-delà, limitée ici par l'échantillonnage de `Grid::fractions`.
- **Entre deux mailles** — la courbure est interpolée à la position de la surface.
- **Avance** — elle est lue sur la surface déplacée de 0,2 pas de plus, ce qui amortit les rides d'une maille d'environ `0,1 (ω Δt)²` par pas et presque pas les autres. Propre au projet.
- **Pas** — `Δt ≤ √(2 ρ h³ / (C σ))`, `C = 20` dans le plan et 56 dans l'espace : estimation du projet, pas une démonstration.

**Enseignements.** Une moyenne simple des deux courbures, ou une courbure copiée des voisines, faisait exploser une goutte au repos en quelques périodes, alors que la courbure était juste à 2 % : **vérifier aussi la durée**, pas seulement la précision au départ.

**Coût mesuré** (avant les accélérations du 26 décembre ; 25 décembre 2026, Ryzen 7 5800H, release, Docker actif, un passage) : 40 ms par pas en 32³ et 335 ms en 64³ avec 8 fils ; 73 et 643 ms avec un seul. En 64³, une seconde d'effondrement demande plusieurs centaines de pas : loin du temps réel. En 32³, le temps se partage entre la surface, le prolongement et la pression.

**Cas de référence** — voir « Surface libre » dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `crates/physics-fluids` (`FreeSurfaceFlow`). Implémenté et vérifié ; visible dans les scènes `eau` et `lave` du bac à sable. Objets plongés : [corps dans un liquide](floating-bodies.md). Décision : [ADR 0030](../../../design/adr/0030-volume-of-fluid-for-free-surfaces.md) et [ADR 0033](../../../design/adr/0033-viscosity-and-surface-tension.md).

## Sources

- L. C. Malan et al., *Direct Numerical Simulations of pore competition in idealized micro-spall using the VOF method*, [arXiv 1711.04561](https://arxiv.org/pdf/1711.04561) : §2 et §3 lus (surface libre à une phase, pression, prolongement).
- *PArallel, Robust, Interface Simulator (PARIS)*, [arXiv 2012.11744](https://arxiv.org/pdf/2012.11744) : §3.5, §3.6.2 et annexe A lus (reconstruction, transport, hauteurs, courbure).
- C. Batty, R. Bridson, *Accurate Viscous Free Surfaces for Buckling, Coiling, and Rotating Liquids*, 2008 ([PDF](https://cs.uwaterloo.ca/~c2batty/papers/BattyBridson08.pdf)) : §4 à §6 lus.
- C. Batty, F. Bertails, R. Bridson, *A fast variational framework for accurate solid-fluid coupling*, 2007 ([PDF](https://cs.uwaterloo.ca/~c2batty/papers/Batty07.pdf)) : introduction, §2 et §3 lus ; sert aux [corps dans un liquide](floating-bodies.md).
- J. C. Martin, W. J. Moyce, *An experimental study of the collapse of liquid columns on a rigid horizontal plane*, Phil. Trans. R. Soc. A 244, 1952, p. 312-324 ([PDF](https://www.math.ntu.edu.tw/~shyue/orch08/benchmarks/lowmach/broken-dam/91519.pdf)) : lu, tableaux 1 et 2 relevés sur l'image des pages.
- Formules classiques, sans manuel relu : film de Nusselt, amortissement `2 ν k²` de Lamb et son terme suivant, force et couple de Stokes, gouttes de Rayleigh, relation capillo-gravitaire. La forme rotationnelle de la correction de pression (Guermond et ses coauteurs) est connue de mémoire ; elle est contrôlée par la boule de Stokes.
- Non consultés : Weymouth et Yue (2010) et Gibou et al. (2002), connus par les articles ci-dessus ; Scardovelli et Zaleski (2000), dont la formule de volume est contrôlée par un échantillonnage ; Longuet-Higgins (1972) pour l'ellipse, solution obtenue ici en la reportant dans les équations ; relation de dispersion `ω² = g k tanh(k H)`, classique, sans manuel relu.
