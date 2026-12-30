# Relativité générale autour d'un astre rond

**Sources.**

- [D. Tong, *General Relativity*, § 1.3](https://davidtong.org/pdfs/teaching/general-relativity/gr1.pdf) : équations d'orbite des corps et de la lumière (éq. 1.54), précession.
- [C. M. Will, *The Confrontation between General Relativity and Experiment*, arXiv:1403.7377](https://arxiv.org/pdf/1403.7377) : déviation (éq. 59, 60), retard radar (éq. 62, 63), périhélie (éq. 64, 65 : 42,98″ par siècle).
- [N. Ashby, *Relativity in the Global Positioning System*](https://pmc.ncbi.nlm.nih.gov/articles/PMC5253894/) : `GM` terrestre, `Φ₀/c²`, rayon d'orbite (lu en partie, équations en images : seul le texte a été repris).

## Équations

`r_s = 2GM/c²`, `u = 1/r`, `φ` l'angle, `l` le moment cinétique par unité de masse.

- Corps : `u'' + u = GM/l² + 3GM u²/c²`. Lumière : `u'' + u = 3GM u²/c²`.
- Horloge immobile : `√(1 − r_s/r)` ; en orbite circulaire : `√(1 − 3GM/(r c²))`.
- Champ faible : précession `6πGM/(c² a (1 − e²))`, déviation `4GM/(c² b)`, retard radar aller et retour `(4GM/c³) ln(4 r₁ r₂/b²)`.
- Capture de la lumière sous `b = √27 GM/c²`.

## Méthode et limites

Runge-Kutta d'ordre 4 en `φ`. Astre rond, immobile, sans rotation ni charge ; corps d'épreuve (masse négligeable) ; trajectoires planes. Le temps n'est pas intégré : la scène fait avancer l'orbite à angle constant par seconde, ce n'est pas sa vraie vitesse. Ni ondes gravitationnelles, ni rotation de l'espace-temps, ni cosmologie.

## Cas de référence

Dans `schwarzschild.rs` : Mercure `42,98″` par siècle (à `0,02″`), Soleil `1,75″` (à `0,002″`), trajectoires calculées contre les formules de champ faible (`3e-3`, `4e-3`), capture, horloge de GPS `+38,57 µs/jour` (à `0,02`), écho radar de Mars.

## État

`physics-relativity::schwarzschild`, scène `relativite` (orbite, lumière).
