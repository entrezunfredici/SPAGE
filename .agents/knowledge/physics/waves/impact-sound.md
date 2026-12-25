# Son des chocs, des glissements et des cassures

**Objectif.** Calculer le son d'un solide frappé, traîné ou cassé d'après sa forme, sa matière et le choc, sans son enregistré.

## Équations et unités

Un corps libre vibre selon ses modes propres `φₙ`, normés par `∫ ρ φₙ·φₘ dV = δₙₘ` :

```text
∫ [λ (div u)² + 2 μ ε:ε] dV = ω² ∫ ρ |u|² dV        (quotient de Rayleigh)
q̈ₙ + 2 dₙ q̇ₙ + ωₙ² qₙ = Σ φₙ(xᵢ)·Fᵢ(t)
```

| Symbole | Grandeur | Unité |
| --- | --- | --- |
| `E`, `ν`, `ρ` | Module de Young, coefficient de Poisson, masse volumique | Pa, 1, kg/m³ |
| `λ`, `μ` | Coefficients de Lamé, tirés de `E` et `ν` | Pa |
| `ωₙ`, `dₙ` | Pulsation et décroissance de l'amplitude | rad/s, 1/s |
| `η` | Facteur de perte de la matière | 1 |
| `F` | Force de contact : demi-sinusoïde d'intégrale `J` | N |
| `ρ₀ c` | Impédance de l'air (`1,204 kg/m³`, `343 m/s`) | Pa·s/m |

**Durée du choc** (Hertz, deux boules) — `T = 2,87 (m² / (R E*² V))^(1/5)`, avec `1/m`, `1/R` et `1/E*` sommes des deux corps et `Eᵢ* = Eᵢ/(1 − νᵢ²)`.

**Son émis** — un mode de surface vibrante `S` émet la puissance `½ ρ₀ c σ q̇² ∫ (φ·n)² dS`. L'efficacité `σ` est celle d'une sphère de même aire : ordre 0 (elle respire) pour la part qui change le volume, ordre 2 (elle s'ovalise) pour le reste, soit `σₙ(x) = 1 / (x² |hₙ'(x)|²)`, `x = ω a / c`. D'où `d = η ω / 2` + perte par le son, et la pression à `r` : même puissance dans toutes les directions.

**Bruit d'accélération** — le corps change de vitesse de `ΔV = J/m` et pousse l'air. Sphère rigide de rayon `a`, pour un saut immédiat : `p = ρ₀ c ΔV (a/r) cos θ e^(−s) (cos s − sin s)`, `s = c t/a` ; moyenne quadratique sur `θ`. Il domine souvent pour les petits objets et les matières qui sonnent peu.

**Appuis** — chaque contact durable, de charge `N`, est un ressort de Hertz `k = (6 E*² R N)^(1/3)` posé sur un massif infini de la matière d'en face, de mobilité (part qui emporte l'énergie)

```text
G(ω) = ω² β(ν) / (ρ c_t³)
```

`β` est l'intégrale de Lamb pour une charge verticale ponctuelle (`0,148` à `ν = 0,25`, dont `67 %` dans l'onde de surface). Avec `η_c` le facteur de perte du contact et `s = G/ω + η_c/k`, chaque appui ajoute au mode la décroissance `½ (φ·n)² s / (ω (1/k² + s²))`. Les fréquences sont supposées inchangées. `η_c = 0,1` dans le bac à sable : **estimation, sans source**, et c'est elle qui étouffe le plus. Mesuré avec ces valeurs, énergie restante après 0,1 s d'un objet d'acier posé sur le sol, sur celle du même objet en l'air : cube plein de 20 cm `89 %`, boule creuse de 20 kg `47 %`, tôle de 60 × 40 × 2 cm `2 %`.

**Glissement** — la force d'appui varie au hasard, avec une valeur efficace `A √(N v)` : le volume suit la puissance de frottement, comme chez van den Doel et al. Le spectre est plat jusqu'à `v / ℓ`, puis baisse de 6 dB par octave. `A = 3` (N pour des N et des m/s) et `ℓ = 0,5 mm` sont des **choix d'écoute**, sans mesure, les mêmes pour toutes les matières. Ce bruit excite les modes de chacun des deux corps.

**Échos** — sources images sur les faces planes : le son qui rebondit semble venir du symétrique de la source, avec un retard et une atténuation en `1/r` exacts. Des rayons (600) partis de l'auditeur trouvent les suites de faces possibles, 6 rebonds au plus ; chaque suite est ensuite vérifiée, obstacles compris. Chaque rebond garde `1 − α` de l'énergie. Une face d'aire `S` renvoie mal les graves : 6 dB par octave sous `f = c a* / (2 S cos θ)`, `a* = 2 d₁ d₂ / (d₁ + d₂)` (Rindel). Les faces d'un même plan s'additionnent : un mur de briques compte comme une grande face.

**Obstacle** — un solide coupe la ligne source-auditeur : le son direct est remplacé par deux chemins.

- *Contournement* : dans 96 demi-plans autour de cette ligne, un fil tendu passe par-dessus les obstacles et donne le détour `δ(φ)`. Le son vaut `(1/2π) ∫ e^(i k δ(φ)) dφ` fois le son direct (Kirchhoff, points éloignés des bords) : les graves passent mieux que les aigus. Une direction qui passerait sous le sol, ou au ras du sol sous un mur posé, est fermée. Le son semble venir du plus court détour.
- *Traversée* : paroi souple de masse `m` par m² (loi de masse, incidence droite), amplitude `1 / (1 + i π f m / (ρ₀ c))`.

**Cassure** — la force qui tenait la section disparaît : chaque morceau sonne comme sous un échelon de force `¼ σ_t V^(2/3)` (flexion : la moitié de la section tire, de 0 à la résistance `σ_t`), pendant la traversée du morceau par une onde de cisaillement. **Estimation du projet**, sans source.

## Hypothèses et limites

- Petites vibrations, matière isotrope et homogène. Bois : module le long des fibres pris dans toutes les directions.
- Les appuis sont ceux de l'instant du choc : un objet qui retombe ensuite n'étouffe pas le son déjà lancé. Soudures, colle et mortier n'étouffent pas. Le voisin est un massif infini : il ne renvoie rien. Le bac à sable coupe tout son à 2 s.
- Forme d'un choc réel inconnue : le rayon de contact est celui d'une boule de même masse. Une face à plat ou un coin n'ont pas cette durée.
- Le niveau est un ordre de grandeur. Les modes de même fréquence (formes symétriques) ajoutent leurs pressions avec un signe arbitraire : un facteur 2 environ. Aucune comparaison à un enregistrement.
- Chaque pièce d'un assemblage, ou chaque morceau d'une pièce creuse ou percée, sonne comme si elle était seule.
- Une pièce plus légère que son volume plein (le boulet de 20 kg) est creuse, avec une cavité de même forme.
- Échos : 32 au plus par bruit et 6 rebonds, donc pas de longue réverbération dans une salle fermée. Les boules ne renvoient rien. Absorption et pertes ne dépendent pas de la fréquence.
- Obstacles : la formule suppose source et auditeur loin des bords ; tout près, les graves sont faux. Elle donne 2 à 3 dB d'affaiblissement de plus que la courbe mesurée de Maekawa. Les détours de plus de 6 m sont négligés. Un écho coupé par un obstacle est perdu, sans contournement. Les boules et le bloc mou ne cachent rien. La traversée ignore la raideur du mur et ses fentes.
- Ni absorption de l'air, ni effet Doppler ; le solveur d'ondes n'est pas utilisé.
- Glissement : ni crissement (vibration entretenue par le frottement), ni bruit de roulement.
- Muets : bloc mou, corps du joueur, sol, fixations qui cèdent sans que la pièce casse.

## Matières

Module et coefficient de Poisson : `Material::elasticity`, dans `crates/physics-structures/src/elasticity.rs` ; `estimated` marque ce qui n'a pas de source. Lus : la plupart des métaux purs, acier, inox, fonte, laiton, bronze, granite, marbre, béton, verre. Un intervalle lu est remplacé par une valeur au milieu (verre 50–90 GPa : 70). Estimés : les autres.

**Absorption à chaque rebond**, vers 1 kHz — sol en béton `0,02`, brique `0,04`, bois `0,07`, verre `0,03`, pierre `0,02` ; métaux et minéraux `0,01`, sans valeur trouvée.

**Facteur de perte** — lu pour cinq matières seulement : acier `6e-4`, aluminium `1e-4`, cuivre `2e-3`, laiton `1e-3`, plomb `2e-2`. Tout le reste est estimé (`loss_estimated`), alors qu'il décide de la durée du son.

## Méthode numérique

Rayleigh-Ritz sur les monômes `xˡ yᵐ zⁿ`, `l + m + n ≤ N` (algorithme « xyz ») : fréquences par excès, qui baissent quand `N` augmente. Intégrales de volume ramenées aux triangles de la surface (Gauss ; moins de points sur les petits triangles). Problème propre par Cholesky, Householder et QL. Pavé 0,4 × 0,3 × 0,2 m : premier mode à 1,5 % de sa valeur au degré 8 avec `N = 5`. Oscillation forcée intégrée exactement pendant le choc, valeur par valeur pendant un glissement. Un glissement est découpé en bruits de 67 ms qui se recouvrent de moitié.

**Volume à l'écoute** — présentation, pas physique : l'écart en décibels entre bruits forts et faibles est divisé par deux (`Voice::balance`).

**Cas de référence** — « Son des chocs » dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `crates/physics-acoustics` (modèle), `apps/sandbox/src/sound.rs` et `scene/noise.rs` (écoute). Décision : [ADR 0028](../../../design/adr/0028-impact-sound.md).

## Sources

Consultées le 25 décembre 2026.

- Chadwick, Zheng et James (2012), [*Precomputed Acceleration Noise for Improved Rigid-Body Sound*](https://research.cs.cornell.edu/Sound/impact/PrecomputedAccelerationNoise2012.pdf) : durée de Hertz, bruit d'accélération, poussée en demi-sinusoïde, seuil de vitesse.
- Saviot (2021), [article sur PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC8308452/), ouvert en partie : méthode de Rayleigh-Ritz « xyz ».
- Sika, [*Damping of structure-borne noise in automobiles*](https://automotive.sika.com/dam/dms/global-industry/r/damping-of-structure-bornenoiseinautomobiles.pdf), tableau 1 : facteurs de perte.
- Wikipédia, [*Elastic properties of the elements (data page)*](https://en.wikipedia.org/wiki/Elastic_properties_of_the_elements_(data_page)) ; Engineering ToolBox, [modules](https://www.engineeringtoolbox.com/young-modulus-d_417.html) et [coefficients de Poisson](https://www.engineeringtoolbox.com/poissons-ratio-d_1224.html).
- van den Doel, Kry et Pai (2001), [*FoleyAutomatic*](https://www.cs.mcgill.ca/~kry/pubs/foleyautomatic/foleyautomatic.pdf) : glissement, volume lié à la puissance de frottement, spectre du profil.
- Sengpiel, [coefficients d'absorption](https://sengpielaudio.com/calculator-RT60Coeff.htm).
- **Vus en extrait de recherche seulement** : Rindel, [*Acoustic design of reflectors in auditoria*](https://www.ioa.org.uk/system/files/publications/JH%20RINDEL%20ACOUSTIC%20DESIGN%20OF%20REFLECTORS%20IN%20AUDITORIA.pdf) (1992) et l'article de 2005 : la formule de `f` y est donnée, celle de `a*` vient de mémoire et s'accorde avec la première zone de Fresnel ; Miller et Pursey (1955), [partage de l'énergie](https://data-ww3.ifremer.fr/BIB/Miller_Pursey_PRSLA1955.pdf) : `β` a été recalculé ici, la part de deux tiers est confirmée par l'extrait d'un [article](https://arxiv.org/pdf/1809.05841).
- Obstacles, **vus en extrait de recherche seulement** : courbe de Maekawa `10 lg(3 + 20 N)` ([Arup](https://strutt.arup.com/help/Environmental_Noise/EnviroBarrierAtten.htm) pour `N = 2δ/λ`) et [loi de masse](https://archive.nptel.ac.in/content/storage2/courses/112104176/pdf/35.pdf). L'intégrale de contournement et la formule de la traversée ont été dérivées ici.
- **Non ouvert** : Visscher et al. (1991), article d'origine de la méthode « xyz » ; les efficacités de sphère et le pulse de Kirchhoff ont été dérivés ici et vérifiés par des tests, sans relecture dans un ouvrage.
