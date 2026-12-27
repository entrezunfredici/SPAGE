# Liquide qui fond et durcit

**Objectif.** Donner une température au liquide à surface libre ([fiche](../fluid-dynamics/free-surface.md)), le faire refroidir, durcir et fondre. Premier usage : la lave.

## Équations

- **Énergie** — chaque maille porte une énergie massique `h` (J/kg), nulle au début de la fusion ; `T(h)` et la part de liquide viennent de `Melting` ([fiche](states-of-matter.md)).
- **Bilan** — `ρ (∂h/∂t + u·∇h) = ∇·(k ∇T)`, avec `ρ` constant (kg/m³), `k` la conductivité (W/(m·K)), la même pour le solide et le liquide.
- **Surface libre** — flux perdu `ε σ (T_s⁴ − T_a⁴) + H (T_s − T_a)` (W/m²) : `ε` émissivité, `σ` constante de Stefan-Boltzmann, `H` échange avec l'air (W/(m²·K)), `T_a` température de l'air. La température de surface `T_s` équilibre ce flux et la conduction à travers la demi-épaisseur de liquide de la maille.
- **Parois** — isolantes, à température fixée ou à flux fixé.
- **Corps** — une température uniforme par corps, réchauffé par conduction.
- **Corps qui fond** (`Body::with_melting`) — à la température de fusion, la chaleur reçue `Q` fond la masse `Q / L_f` (`L_f` : du solide au liquide, J/kg), qui passe au liquide. Le corps garde ses proportions : sa taille varie comme la racine cubique de sa masse.
- **Solide** — un liquide de très grande viscosité, `μ(T, part de liquide)`.

## Méthode

- Transport de `h` avec les mêmes flux que le volume de liquide, pente limitée.
- Conduction implicite, résolue par itérations de Jacobi sur `h + a T(h) = b`, exactes maille par maille. Le bilan final passe par des échanges entre voisines : la chaleur est conservée quelle que soit la précision des itérations.
- Viscosité par maille, moyenne harmonique aux arêtes : entre deux couches, la moins visqueuse glisse.
- Un corps qui ne couvre plus aucun centre de maille échange `4 π k R (T − T_corps)`, solution établie autour d'une boule de rayon `R`. Sous une demi-maille de rayon, il est à verser dans le liquide.
- Le liquide dû par la fonte et sa chaleur sont rendus à la surface et aux mailles voisines : les bilans globaux tombent juste. Le même report corrige la chaleur des mailles qu'un corps mobile couvre et découvre : elles peuvent dépasser un peu la lave la plus chaude (`1,5 K` observé dans la scène `lave`).
- Une conduction très forte (`k` de l'ordre de `10⁵ W/(m·K)` sur des mailles de quelques mm) n'est pas résolue dans le nombre d'itérations permis : erreur `Diverged`.

## Hypothèses et limites

- Masse volumique constante : ni retrait, ni gonflement. La convection par la chaleur est une option (`with_expansion`).
- Rien ne s'évapore. L'ébullition est une option ([fiche](boiling-liquid.md)).
- Le solide **flue** très lentement et ne casse pas : ni résistance, ni fissure, ni morceau. Il reste dans la grille du liquide.
- Une croûte plus mince qu'une maille n'est pas vue ; seule sa température de surface l'est.
- Un corps n'a pas de rayonnement propre. Il fond d'un bloc : ni coin arrondi, ni cœur froid, ni croûte de liquide figé autour de lui.
- `with_haste(f)` fait passer la chaleur `f` fois plus vite que le mouvement : **non physique**, pour l'affichage. La scène `lave` l'utilise à 300 et l'écrit à l'écran.

## Basalte de la scène `lave`

| Grandeur | Valeur | Origine |
| --- | --- | --- |
| Solidus | 980 °C | Peck |
| Liquidus | 1160 °C | **Choisi** pour avoir la moitié de cristaux à 1065 °C, comme Peck |
| Chaleur de fusion | 377 kJ/kg (90 cal/g) | **Choisie** : Peck donne 80 ± 10 cal/g pour 80 % de cristaux |
| Chaleur massique | 1142 J/(kg·K) | Formule de Peck, vers 730 °C |
| Conductivité | 1,9 W/(m·K) | Diffusivité de Peck, 6·10⁻⁷ m²/s |
| Émissivité, échange avec l'air | 0,9 ; 10 W/(m²·K) | Ordres de grandeur, sans source |
| Viscosité | 100 Pa·s fondue, 10⁶ figée | **Choisie** ; Peck donne des valeurs bien plus grandes sous 1065 °C (unité non précisée) |

## Aluminium de la scène `fonte`

`2377 kg/m³` et dilatation `1,3·10⁻⁴ 1/K` (Assael), conductivité `95 W/(m·K)` : loi de Wiedemann-Franz appliquée à la résistivité de Desai, `92` à la fusion et `100` à 1150 K. Chaleur accélérée 30 fois, écrit à l'écran.

## Vérification

Tests : `crates/physics-fluids/tests/melt.rs` et `thaw.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Fusion et solidification ».

## Sources

- [Peck, lac de lave d'Alae, USGS PP 935-B, 1978](https://pubs.usgs.gov/pp/0935b/report.pdf) : propriétés et épaisseur de croûte mesurée
- [Lesher et Spera, propriétés des magmas](https://magma.geol.ucsb.edu/papers/Lesher%2CSpera_EoV.pdf) : comparaison des ordres de grandeur
- [Assael et al. 2006, densité de l'aluminium et du fer liquides](https://srd.nist.gov/JPCRD/jpcrd704.pdf)
- [Desai et al. 1984, résistivité de l'aluminium](https://srd.nist.gov/jpcrdreprint/1.555725.pdf), tableau 1
- Solution de Neumann du front de gel : écrite de mémoire, **aucune source ouverte**

**Module** — `crates/physics-fluids` (`melt.rs`, `interface.rs`, `viscous.rs`). Décision : [ADR 0036](../../../design/adr/0036-states-of-matter.md).
