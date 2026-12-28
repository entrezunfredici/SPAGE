# Feu

**Objectif.** Flammes d'une nappe de combustible ou de pièces en bois dans l'air. Modules : `crates/physics-fluids/src/burn.rs`, `crates/physics-thermal/src/skin.rs`, `apps/sandbox/src/scene/fire.rs` ([ADR 0038](../../../design/adr/0038-fire-explosions-and-chemistry.md)).

## Équations

Combustible, oxygène et fumée (kg/m³) sont portés et mélangés par l'[air dilatable](../fluid-dynamics/air-and-bodies.md).

- Vitesse limitée par le mélange : `min(ρ_c, ρ_O₂/s) / τ`, `s` : kg d'oxygène par kg de combustible.
- `τ` est le plus court de trois temps (FDS), `Δ` étant le côté d'une maille : diffusion `Δ²/D`, tourbillons `0,4 Δ / √(2k/3)`, gravité `√(2Δ/g)`.
- Extinction si la part de moles d'oxygène passe sous `0,135 (873 − T)/(873 − T₀)`.
- Une maille s'allume si elle ou une voisine dépasse 500 K (moyenne de maille), ou par une étincelle.
- Part rayonnée : 0,35 dans le bac à sable. Le reste chauffe le gaz.
- Boîte ouverte : au bord, une part du gaz est remplacée par de l'air frais, à pression constante.

Sous la surface d'une pièce : conduction à une dimension jusqu'à son milieu, échange avec l'air, rayonnement reçu et émis. Le bois se change en gaz à 620 K en absorbant 1,8 MJ/kg ; ce gaz dégage 13 MJ/kg.

Nappe : `ṁ'' = ṁ''∞ (1 − exp(−kβ D))`.

| Combustible | `ṁ''∞` (kg/(m²·s)) | `kβ` (1/m) | Chaleur (MJ/kg) |
| --- | --- | --- | --- |
| Essence | 0,055 | 2,1 | 43,7 |
| Pétrole brut | 0,0335 (0,022 à 0,045) | 2,8 | 42,6 |

## Hypothèses et limites

- La flamme est trop froide de 25 à 40 % près du brûleur sur des mailles d'un tiers de sa largeur, plus grosses encore dans le jeu.
- Dans le bac à sable, l'air et les flammes contournent les pièces, qui cachent aussi le rayonnement (flammes groupées par 0,9 m, un rayon vers le centre de chaque pièce). Pas de poussée. L'air ignore les morceaux cassés et les formes dessinées complexes ; une pièce fine devant des mailles de 30 cm ne le dévie qu'en moyenne.
- Une plaque de 2 × 2 m à 1,2 m au-dessus du bac d'essence : l'air à 2,4 m passe de 662 à 369 K, mais 6 s simulées prennent 9,6 s au lieu de 5,1.
- Un seul feu à la fois, dans une boîte de 3 × 3 × 4,8 m (4,8 × 4,8 × 7,7 m pour le pétrole), en mailles de 30 et 48 cm.
- Une pièce a une seule température de surface ; elle rétrécit sans charbon ni perte de résistance. Une pièce en feu reçoit 25 kW/m² de sa propre flamme.
- Les pièces chauffent 30 fois plus vite qu'en vrai (affiché à l'écran). La puissance de la flamme n'est pas accélérée.
- Une pièce trempée au quart de sa hauteur ne brûle pas.
- Le débit de la nappe est imposé : il ne dépend pas de la chaleur qu'elle reçoit. Le niveau du bassin ne baisse pas. Le pétrole flotte sur l'eau : [deux liquides](../fluid-dynamics/two-liquids.md).
- Une pièce mouillée par le jet ou la nappe d'eau donne sa chaleur à l'eau sur sa part mouillée, et l'autre part à l'air ; elle s'éteint sous la température de pyrolyse. Comme la chaleur des pièces est accélérée, l'eau s'y évapore aussi vite.

## Sources

- K. McGrattan et al., *FDS Technical Reference Guide*, version 6.8.0 : mélange, extinction, part rayonnée.
- B. J. McCaffrey, [NBSIR 79-1910](https://nvlpubs.nist.gov/nistpubs/Legacy/IR/nbsir79-1910.pdf) (1979) : flammes mesurées.
- V. Babrauskas (1983) : nappes. **Valeurs lues dans un extrait de recherche, article non ouvert.**
- **De mémoire, à confirmer** : bois (620 K, 1,8 et 13 MJ/kg), flux de sa flamme, part de fumée, conductivités et chaleurs massiques des pièces, viscosité du brut.

## Chalumeau sur une grande pièce

Au-delà de 1,5 m² de surface, le chalumeau du bac à sable ne chauffe que l'endroit visé : un disque de 12 cm de rayon, 250 kW/m², avec sa propre couche de conduction (`Skin`) vers la profondeur ; rien ne passe sur les côtés. Sur le bois, le feu part de là et son rayon grandit de 1 mm/s (accéléré 30 fois, comme la chaleur des pièces) ; quand il couvre la moitié de la surface, la pièce brûle entière. Flux et vitesse sont des ordres de grandeur choisis, sans source. Les petites pièces, les métaux qui brûlent et les parois d'un volume fermé chauffent toujours d'un bloc.
