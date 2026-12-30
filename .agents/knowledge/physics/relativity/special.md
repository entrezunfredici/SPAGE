# Relativité restreinte

**Source.** [D. Tong, *Dynamics and Relativity*, chapitre 7](https://davidtong.org/pdfs/teaching/dynamics-and-relativity/dynrel7.pdf) (université de Cambridge) : transformations de Lorentz, dilatation du temps, composition des vitesses (§ 7.2.5), quantité de mouvement et énergie (éq. 7.24 à 7.27), accélération propre constante (éq. 7.32 et 7.33). `c = 299 792 458 m/s`, exacte ([NIST](https://physics.nist.gov/cgi-bin/cuu/Value?c)).

## Équations

- `γ = 1/√(1 − v²/c²)` ; `t' = γ (t − v x/c²)`, `x' = γ (x − v t)`.
- `p = γ m v`, `E = γ m c²`, `dp/dt = F` dans le référentiel du calcul, `dτ = dt/γ`.
- Champ magnétique uniforme : `p` tourne à la pulsation `q B/(γ m)`.
- Force constante depuis le repos : `v = a t/√(1 + a² t²/c²)`, `x = (c²/a)(√(1 + a² t²/c²) − 1)`, `a = F/m`.

## Méthode et limites

L'état est la quantité de mouvement : la vitesse reste sous `c`. La force constante est intégrée exactement pour `p`, par Simpson pour le lieu et le temps propre ; la rotation magnétique est exacte. Pas de champ électromagnétique variable, pas de rayonnement de la charge accélérée, pas de collisions.

Le paradoxe des jumeaux de la scène suppose un demi-tour instantané.

## Cas de référence

Dans `special.rs` : composition des vitesses (`0,9c + 0,9c = 1,8c/1,81`), invariance de l'intervalle, horloge en mouvement, hyperbole à force constante (`1e-12`), limite newtonienne, électron à `0,99 c` dans 1 T.

## État

`physics-relativity::special`, scène `relativite` (voyage, poussée).
