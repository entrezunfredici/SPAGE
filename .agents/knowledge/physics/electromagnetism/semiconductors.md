# Semi-conducteurs : jonction P-N, DEL, cellule solaire, transistor

## Phénomène et objectif

Un contact entre une pièce dopée P et une pièce dopée N laisse passer le courant de P vers N, éclaire (DEL) ou débite au soleil (cellule). Deux jonctions de part et d'autre d'une base mince font un transistor ; une grille isolée sur cette base ouvre un canal (effet de champ).

## Équations

- Shockley : `I = I_s (e^(V / (n V_T)) − 1) − I_L`, avec `V_T = k T / q` et `V` du côté P au côté N.
- `I_s = J_s A (T/300)³ exp(−E_g / (n k) · (1/T − 1/300))`.
- Effet photovoltaïque au soleil : `I_L = η J_sc A cos θ`, `θ` entre la direction du soleil et la normale de P vers N, `J_sc` le courant de tous les photons plus énergiques que `E_g` (limite de Shockley et Queisser), `η` la part recueillie par le cristal.
- Sous une DEL : `I_L = η E A / E_g(DEL)` si `E_g(DEL) ≥ E_g(cellule)`, sinon 0, `E_g` en eV se lisant en volts. Éclairement `E = P cos θ / (4π d² + A_DEL)`, `P = 0,3 V I`.
- Sous un corps chaud (gris, à `T`) : `I_L = η E A · 15 / (π⁴ k T/q) · ∫ₓ^∞ u²/(eᵘ−1) du`, `x = E_g q/(k T)` : les photons au-dessus de la bande (loi de Planck). Métal au-dessus de 900 K : `P = 0,9 σ T⁴ A` ; flamme : la puissance rayonnée par ses mailles, `T = 1400 K`.
- Ombre et éclairement moyennés sur neuf points de la face N.
- Chaleur : la face N reçoit `0,9 (1000 W/m² · cos θ + E) A`, moins la puissance électrique rendue.
- DEL : une part 0,3 de `V I` sort en lumière, le reste chauffe.
- Transistor (Ebers et Moll, forme « transport ») : à travers la base passe `J = I_s (e^(V_e / V_T) − e^(V_c / V_T))` ; chaque jonction garde une saturation `I_s / β`, `β` étant le gain quand son côté sert d'émetteur.
- Gain : `β = 100 · (10 mm / w) · k`, `w` l'épaisseur de la base, `k = 3` pour un côté fortement dopé (`SILICIUM N+`, `P+`), 1 sinon. `V_e`, `V_c` : tensions des jonctions de l'émetteur et du collecteur.

- Effet de champ (Shichman et Hodges, canal N) : avec `V_ov = V_gs − V_t > 0`, `I = k (V_ov V_ds − V_ds² / 2)` si `V_ds < V_ov`, `k V_ov² / 2` au-delà ; `k = µ C_ox W / L`. Source : le bout le plus bas (N), le plus haut (P). La grille ne prend aucun courant.

## Valeurs

Grille : `µ_n = 0,06`, `µ_p = 0,025 m²/(V·s)`, `C_ox = 1,73·10⁻³ F/m²` (oxyde de 20 nm), `L = 10 µm`, `V_t = 2 V`, `W` = aire sous l'isolant divisée par l'épaisseur de la base. Silicium `N+`, `P+` : résistivité 2·10⁻⁴ et 5·10⁻⁴ Ω·m. Chaleur : silicium 148 W/(m·K) et 700 J/(kg·K) ; InGaN 130 et 490 ; AlInGaP 10 et 400. Toutes écrites de mémoire.

| Matière | `E_g` (eV) | `J_s` (A/m²) | `n` | `J_sc` (A/m²) |
| --- | --- | --- | --- | --- |
| Silicium | 1,12 | 2·10⁻⁸ | 1 | 438,1 |
| AlInGaP (rouge) | 1,9 | 5,1·10⁻¹³ | 2 | 169,3 |
| InGaN (bleu) | 2,75 | 3·10⁻²² | 2 | 34,8 |

`J_s` du silicium vient de la formule de la jonction longue pour un dopage de 10¹⁶ cm⁻³, avec `n_i`, mobilités et longueurs de diffusion écrits de mémoire. `J_sc` est calculé en intégrant les photons du spectre ASTM G173-03 global (1000 W/m²) jusqu'à `hc / E_g`. Ceux des DEL sont **ajustés** pour donner environ 2,1 V et 3,2 V à la densité de courant d'une puce. `η` vaut 0,913 pour le silicium (40 mA/cm² usuels, de mémoire), 0,77 pour le rouge (cellule GaInP certifiée à 13 mA/cm²) et 0,39 pour le bleu (rendement quantique à 450 nm d'une cellule à puits InGaN). La part absorbée (0,9), la température des suies (1400 K), les résistivités, la part de lumière (0,3), la conductivité thermique (148 W/(m·K)) et la résistance de métallisation (1 mΩ·cm²) sont aussi de mémoire, comme ordres de grandeur.

## Hypothèses et limites

- Jonction idéale dès que les deux pièces se touchent ; aucun cristal à raccorder.
- Faces des pièces dopées métallisées : `R = 10⁻⁷ Ω·m² / A`, sans dépendre de la force.
- Entre deux matières différentes, la plus large bande l'emporte.
- Grille : une plaque de verre, de borosilicate ou de silice fondue touchant la base, et sur une autre de ses faces un métal. Comme pour la cellule, la plaque est prise aussi mince que dans une puce. Ni capacité ni charge gardée : une grille débranchée ferme le canal, alors qu'une vraie le garde ouvert. Pas de claquage de l'oxyde.
- Transistor à jonctions : au silicium seulement. La base est une pièce de 12 mm au plus, prise par deux faces opposées entre deux pièces du type contraire ; plus épaisse, ce sont deux diodes dos à dos. Le seuil est une échelle de jeu : une vraie base fait moins d'un micromètre. Le gain ne varie ni avec le courant ni avec la température. Pas d'effet Early.
- Ni claquage à rebours, ni capacité. Une pièce ne meurt que par la fusion, bien au-delà d'une vraie puce.
- Le joueur ne fait pas d'ombre. Seules les faces N des jonctions sont chauffées par la lumière ; le reste du décor ne chauffe pas au soleil. La tension baisse quand la cellule chauffe.
- La lumière des DEL ne sert qu'aux jonctions : rien d'autre n'en est éclairé à l'écran. Chaque source est un point qui rayonne de tous côtés ; le pas de calcul suivant la reçoit.
- Ne rayonnent pas sur les cellules : le point d'allumage d'un chalumeau, le brûleur, les arcs et les étincelles.
- `η` ne dépend pas de la couleur reçue ; une vraie DEL, faite pour émettre, recueille moins qu'une cellule.

## Méthode numérique

Newton sur la tension de chaque jonction, chaque tour étant un réseau linéaire ; le pas est limité par le logarithme au-delà du coude, comme dans SPICE. Une conductance de 10⁻⁹ S reste en parallèle. Les courants qui traversent les bases commandent les tensions les uns des autres : à chaque tour, la réponse du réseau à 1 A de chacun donne un petit système linéaire, résolu en une fois.

## Cas de référence

`crates/physics-electromagnetism/tests/junctions.rs` : boucle source, résistance et diode comparée à une dichotomie (10⁻⁶ V) ; environ −2 mV/K ; cellule en court-circuit et à vide ; courant solaire de chaque cristal et lumière trop faible pour sa bande ; courant sous un corps chaud comparé à la loi de Planck intégrée pas à pas (0,2 %) ; transistor en émetteur commun, NPN et PNP, actif, saturé et bloqué, comparé aux équations d'Ebers et Moll (10⁻⁵ V) ; canal N et P dans les deux sens, coupé, linéaire et saturé, comparé à la solution exacte ; gain selon l'épaisseur et le dopage ; deux transistors en cascade, gain `β² + 2β` à 0,15 % (la fuite d'une jonction bloquée est amplifiée). `a_small_current_in_the_base_drives_a_large_one` : la scène `transistor`. `junctions_light_block_and_generate` : la scène `diode`, avec une planche devant la cellule. `cells_in_series_light_a_led_that_a_sensor_sees` : la scène `solaire`. `a_cell_is_partly_shaded_and_warms_in_the_sun` et `a_red_hot_bar_lights_a_cell` : ombre partielle, échauffement et métal rouge.

## Sources

- Forme de `I_s` d'une jonction longue : <https://lampz.tugraz.at/~hadley/psd/L6/pnIV.php> (résumé de recherche).
- Tensions des DEL rouge et bleue : fiches Broadcom, <https://docs.broadcom.com/doc/AV02-4540EN> (extrait de recherche).

- Rendements : cellule GaInP, <https://www.osti.gov/pages/servlets/purl/1479869> (extrait de recherche) ; cellule InGaN, <https://pubs.aip.org/aip/apl/article-abstract/98/20/201107/321896/High-quantum-efficiency-InGaN-GaN-multiple-quantum> (résumé).
- Spectre solaire : ASTM G173-03, tel que distribué par <https://github.com/pvlib/pvlib-python>.

## Module

`physics-electromagnetism/src/semiconductor.rs`, `apps/sandbox/src/scene/circuit.rs`. Implémenté.
