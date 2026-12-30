# Ondes gravitationnelles d'une binaire

**Sources.**

- [C. M. Will, arXiv:1403.7377](https://arxiv.org/pdf/1403.7377) : perte de période (éq. 86), pulsar B1913+16 (table 7, § 9 ; prédiction `Ṗ = −2,402531 × 10⁻¹²`).
- [LIGO et Virgo, *The basic physics of the binary black hole merger GW150914*, arXiv:1608.01940](https://arxiv.org/pdf/1608.01940) : formule du quadripôle (éq. 4), masse chirp (éq. 6), montée en fréquence (éq. 7 et 8), validité sous 150 Hz.

## Équations

`𝓜 = (m₁m₂)^{3/5}/(m₁+m₂)^{1/5}`, `K = G𝓜/c³`.
`Ṗ = −(192π/5) (2πK/P)^{5/3} F(e)`, `F = (1 + 73e²/24 + 37e⁴/96)/(1 − e²)^{7/2}`.
Temps restant à la fréquence `f` : `5/((8πf)^{8/3} K^{5/3})`.
Amplitude vue de face : `4 G μ (ω r)²/(c⁴ d)`, tirée de l'éq. (4) pour une orbite circulaire.

## Limites

Ordre le plus bas : ni corrections post-newtoniennes, ni rotation des corps, ni fusion, ni anneau final. La scène arrête la descente à un écart de `3,4 GM/c²` et dessine ensuite un seul trou, sans le calculer. Trajectoire circulaire seulement (l'excentricité ne sert qu'à `Ṗ`). Les ondes n'agissent pas sur `physics-gravitation`.

## Cas de référence

Dans `waves.rs` : Hulse et Taylor à `2e-4` ; GW150914 (`𝓜 = 30 M☉`), 0,15 à 0,2 s au-dessus de 35 Hz et amplitude de l'ordre de `1e-21` à 410 Mpc ; phase, fréquence et `Ṗ` cohérentes à `1e-8`.
