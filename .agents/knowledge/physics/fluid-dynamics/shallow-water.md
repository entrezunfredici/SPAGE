# Nappe d'eau peu profonde

**Objectif.** Eau versée hors des bassins : elle coule sur le sol, bute contre les murs, remplit ce qui est construit, porte et mouille les pièces. Modules : `crates/physics-fluids/src/shallow.rs`, `Panels::loads`, `apps/sandbox/src/scene/flood.rs` ([ADR 0039](../../../design/adr/0039-shallow-water.md)).

## Équations

Saint-Venant, moyenne sur l'épaisseur `h` (m), vitesse horizontale `u` (m/s), sol `z` (m) :

- `∂h/∂t + ∇·(h u) = 0`
- `∂(h u)/∂t + ∇·(h u ⊗ u + ½ g h²) = −g h ∇z − (3 ν / h + c |u|) u`

Le frottement réunit le film laminaire (`3 ν u / h`, écoulement de Nusselt) et une part turbulente (`c = 0,003`, ordre de grandeur de mémoire).

**Bord d'une flaque.** La tension de surface retient le bord sur du sec avec `½ ρ g e²` par mètre. Le bord n'avance que si `½ g h² + h uₙ²` dépasse `½ g e²`, et l'eau y perd au plus cette poussée. `e = 2 ℓ sin(θ/2)` est l'épaisseur d'une grande flaque ; `e = 3 mm` pour l'eau (`ℓ = 2,7 mm`), de mémoire.

## Hypothèses et limites

- Eau peu profonde devant la largeur, pression hydrostatique : ni vague courte, ni déferlement, ni jet dans la nappe.
- Une seule épaisseur par maille et par nappe. Sol et toits sont des nappes séparées, quatre toits superposés au plus.
- Ni évaporation naturelle, ni infiltration.

## Méthode

Volumes finis sur mailles carrées : pentes limitées (minmod) de `h`, `h + z` et `u`, reconstruction hydrostatique, flux HLL, pas de Heun, frottement semi-implicite. `Δt ≤ 0,25 Δx / (|u| + √(g h))`. Une maille ne donne jamais plus que son eau ; le volume est conservé à l'arrondi. Seul le rectangle mouillé est calculé.

`set_bed` change le sol en cours de calcul : l'eau d'une maille qui monte passe aux mailles voisines.

## Dans le bac à sable

- Nappe de 20 × 20 m, mailles de 10 cm, centrée sur le premier point visé ; l'eau tombe au bord.
- Jet de 15 L/s à 10 m/s (lance de 900 L/min) : chaque goutte vole, pousse la pièce qu'elle frappe (`ρ V Δv`), la mouille, puis rejoint la nappe.
- Une pièce posée fait partie du sol. Une pièce soulevée de 3 cm n'en fait plus partie : l'eau passe dessous.
- Poussée sur une pièce : `ρ g (niveau − z)` sur chaque morceau de surface, avec sous une pièce posée une pression qui passe d'un bord à l'autre (sous-pression d'un barrage-poids) ; plus `½ ρ C (Δu · n)²`, `C = 1`, si elle flotte.
- **Toits.** Une pièce en hauteur, ou une dalle sur des murs, porte sa propre nappe. Passé le bord, l'eau tombe en gouttes d'au moins 0,05 L. Un mur plus haut que le toit la retient. Son poids appuie sur la pièce.
- **Bassins des scènes.** L'eau versée s'y ajoute : voir [deux liquides](two-liquids.md).
- Une poussée sous 5 % du poids d'une pièce posée est ignorée, pour qu'elle puisse dormir.
- Une pièce mouillée retient au plus `0,1 kg/m²`. Cette eau refroidit la part mouillée (`1000 W/(m²·K)`, ordre de grandeur) et s'évapore (`2,59 MJ/kg` depuis 20 °C) : voir [feu](../chemistry/fire.md).

**Limites mesurées** (28 décembre 2026, machine du responsable, autres programmes ouverts) :

- Temps réel (8,3 ms par pas) jusqu'à environ 5 m³ étalés au sol ; 20 m³ : 11 ms par pas en moyenne ; 100 m³ : 25 ms.
- 225 cubes dans 4 m³ : 7,9 ms par pas.
- Une paroi de 5 cm tient l'eau, une de 2 cm fuit. Une fente de 5 cm ne laisse rien passer.
- Le bord de l'eau peut s'arrêter à une demi-maille d'un mur.
- Un toit garde une pellicule d'environ 2 mm. Au-delà de quatre toits superposés, l'eau traverse.
- L'eau versée au-dessus de la vitrine d'air est comptée mais retirée.
- L'eau n'éteint pas l'essence ni le pétrole (elle coule dessous) et n'agit pas sur les flammes elles-mêmes.

## Cas de référence

Voir [les cas](../../../validation/reference-cases.md#nappe-deau-peu-profonde).

## Sources

- Delestre et al., *SWASHES: a compilation of shallow water analytic solutions*, 2013, [arXiv:1110.0288](https://arxiv.org/pdf/1110.0288) : Ritter, Stoker, Thacker (sections 4.1 et 4.2, lues).
- Delestre et al., *FullSWOF: a software for overland flow simulation*, [arXiv:1204.3210](https://arxiv.org/pdf/1204.3210) : schéma (section III, lue). La reconstruction hydrostatique vient d'Audusse et al. (2004), non lu.
- Épaisseur d'une flaque : de Gennes, Brochard-Wyart et Quéré, de mémoire, non relu.
