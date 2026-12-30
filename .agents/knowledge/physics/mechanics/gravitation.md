# Gravitation newtonienne

**Objectif.** Orbites et mouvements d'astres qui s'attirent. La pesanteur uniforme des scènes au sol reste `UniformGravity` (`physics-dynamics`).

## Équations

`aᵢ = Σⱼ G mⱼ (rⱼ − rᵢ) / |rⱼ − rᵢ|³`, unités SI. Chaque corps est donné par `G m` (m³/s²).

- `G = 6,674 30(15) × 10⁻¹¹ m³ kg⁻¹ s⁻²` : [NIST, CODATA 2022](https://physics.nist.gov/cgi-bin/cuu/Value?bg).
- `GM` du Soleil `1,327 124 400 412 794 × 10²⁰ m³/s²` : [JPL, paramètres astrodynamiques (DE440)](https://ssd.jpl.nasa.gov/astro_par.html).
- Deux corps (`μ = G (m₁ + m₂)`) : cercle à `√(μ/r)`, libération à `√(2μ/r)`, période `2π √(a³/μ)`, `1/a = 2/r − v²/μ`, équation de Kepler `E − e sin E = 2πt/T`. Résultats classiques ; les équations d'orbite sont celles de [D. Tong, *General Relativity*, § 1.3.2](https://davidtong.org/pdfs/teaching/general-relativity/gr1.pdf).

## Hypothèses et limites

Corps ponctuels ou boules (pas de marées, pas d'aplatissement), pas de relativité, pas de rotation propre. Deux corps qui se recouvrent se réunissent : masse, volume et quantité de mouvement gardés, énergie et moment cinétique propre perdus.

## Méthode

Saute-mouton (Verlet des vitesses) à pas fixe : ordre 2, symplectique, réversible. Calcul direct de toutes les paires (`O(N²)`). Pas de pas adaptatif : une rencontre très serrée demande un pas plus court.

## Cas de référence

Dans `crates/physics-gravitation/src/tests.rs` : écart à l'ellipse exacte (`e = 0,4`) d'ordre 2 et sous `1e-4` du demi-grand axe ; 100 tours avec énergie à `1e-4`, quantité de mouvement et moment cinétique à `1e-10` ; année terrestre à 1 ua (`365,256 j` à `0,01 j`) ; libération ; réunion.

## État

Crate `physics-gravitation`, scène `gravitation`. Non branchée sur `Simulation` ni sur les pièces du bac à sable. 100 corps gardent quantité de mouvement et moment cinétique à `1e-10` ; coût mesuré selon le nombre de corps ([ADR 0053](../../../design/adr/0053-gravitation-and-relativity.md)).
