# Semi-conducteurs : jonction P-N, DEL, cellule solaire

## Phénomène et objectif

Un contact entre une pièce dopée P et une pièce dopée N laisse passer le courant de P vers N, éclaire (DEL) ou débite au soleil (cellule).

## Équations

- Shockley : `I = I_s (e^(V / (n V_T)) − 1) − I_L`, avec `V_T = k T / q` et `V` du côté P au côté N.
- `I_s = J_s A (T/300)³ exp(−E_g / (n k) · (1/T − 1/300))`.
- Cellule : `I_L = J_L A cos θ`, `θ` entre la direction du soleil et la normale de P vers N.
- DEL : une part 0,3 de `V I` sort en lumière, le reste chauffe.

## Valeurs

| Matière | `E_g` (eV) | `J_s` (A/m²) | `n` | `J_L` (A/m²) |
| --- | --- | --- | --- | --- |
| Silicium | 1,12 | 2·10⁻⁸ | 1 | 400 |
| AlInGaP (rouge) | 1,9 | 5,1·10⁻¹³ | 2 | 0 |
| InGaN (bleu) | 2,75 | 3·10⁻²² | 2 | 0 |

`J_s` du silicium vient de la formule de la jonction longue pour un dopage de 10¹⁶ cm⁻³, avec `n_i`, mobilités et longueurs de diffusion écrits de mémoire. Ceux des DEL sont **ajustés** pour donner environ 2,1 V et 3,2 V à la densité de courant d'une puce. `J_L`, les résistivités, la part de lumière (0,3), la conductivité thermique (148 W/(m·K)) et la résistance de métallisation (1 mΩ·cm²) sont aussi de mémoire, comme ordres de grandeur.

## Hypothèses et limites

- Jonction idéale dès que les deux pièces se touchent ; aucun cristal à raccorder.
- Faces des pièces dopées métallisées : `R = 10⁻⁷ Ω·m² / A`, sans dépendre de la force.
- Entre deux matières différentes, la plus large bande l'emporte.
- Ni claquage à rebours, ni capacité, ni transistor. Une pièce ne meurt que par la fusion, bien au-delà d'une vraie puce.
- Une cellule est tout au soleil ou tout à l'ombre, d'après un seul rayon ; le joueur ne fait pas d'ombre. Elle ne chauffe pas au soleil.
- La lumière des DEL n'éclaire pas les pièces voisines : elle n'est que dessinée.

## Méthode numérique

Newton sur la tension de chaque jonction, chaque tour étant un réseau linéaire ; le pas est limité par le logarithme au-delà du coude, comme dans SPICE. Une conductance de 10⁻⁹ S reste en parallèle.

## Cas de référence

`crates/physics-electromagnetism/tests/junctions.rs` : boucle source, résistance et diode comparée à une dichotomie (10⁻⁶ V) ; environ −2 mV/K ; cellule en court-circuit et à vide. `junctions_light_block_and_generate` : la scène `diode`, avec une planche devant la cellule.

## Sources

- Forme de `I_s` d'une jonction longue : <https://lampz.tugraz.at/~hadley/psd/L6/pnIV.php> (résumé de recherche).
- Tensions des DEL rouge et bleue : fiches Broadcom, <https://docs.broadcom.com/doc/AV02-4540EN> (extrait de recherche).

## Module

`physics-electromagnetism/src/semiconductor.rs`, `apps/sandbox/src/scene/circuit.rs`. Implémenté.
