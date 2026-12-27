# Gaz qui se dilate et corps dans l'air

**Objectif.** Deux ajouts à l'[air chauffé](natural-convection.md) : un gaz à grands écarts de température, et des corps rigides que l'air contourne, pousse, freine, soulève et réchauffe.

## Gaz dilatable (`Heat::as_gas`)

```text
ρ = P / (r T)
∂ρ/∂t + ∇·(ρ u) = 0
∇·u = S = (a (Q + dP/dt) − dP/dt) / P,   a = r / c_p
dP/dt = a / (1 − a) × moyenne(Q),        Q = ∇·(k ∇T) + q
ρ (∂u/∂t + ∇·(u u) − u ∇·u) = −∇p + ∇·(2 μ (D − S/3)) + ρ g + f
```

| Symbole | Grandeur | Unité |
| --- | --- | --- |
| `P`, `p` | Pression du gaz, la même partout ; écart dû au mouvement | Pa |
| `r`, `c_p` | Constante du gaz, chaleur massique à pression constante | J/(kg·K) |
| `S` | Dilatation | 1/s |
| `Q`, `q` | Chaleur reçue, dont celle des sources | W/m³ |
| `μ`, `k` | Viscosité, conductivité ; constantes, ou loi de Sutherland `(T/T₀)^1,5 (T₀ + s)/(T + s)` | Pa·s, W/(m·K) |
| `f` | Poussée d'un ventilateur (`Flow::set_force`) | N/m³ |

C'est la limite des petits nombres de Mach : `r` vient de l'état de référence, `P / (ρ₀ T₀)`.

## Corps (`Flow::add_body`)

- L'air adhère au corps : même vitesse au contact. La pression et le frottement donnent la force et le couple reçus ; Archimède, traînée et air entraîné en découlent, **sans loi de traînée ajoutée**.
- Un corps avec `Body::with_heat` a une seule température, qui change selon la chaleur échangée. Sinon il est isolant.

## Hypothèses et limites

- **Boîte fermée** pour un gaz dilatable : ni entrée, ni sortie, ni ouverture.
- Vitesse petite devant celle du son : ni choc, ni explosion, ni son.
- Ni combustion, ni rayonnement, ni humidité. Un gaz très chaud est calculé, un **feu** ne l'est pas.
- Fluide visqueux exigé avec un corps. Un corps ne doit pas traverser un bord périodique.
- Un corps large de moins de 5 à 6 mailles n'est qu'approché : boule à `8 %` près, **cube de face freiné `40 %` de moins que mesuré** à 3 mailles et `25 %` à 6.
- Température uniforme dans chaque corps.

## Méthode numérique

- `ρ` est transportée sous forme conservative. Masse et énergie se conservent à l'arrondi, sauf au premier pas depuis le repos : l'air n'a pas encore sa vitesse de dilatation (`8e-8` de la masse).
- Frottement et conduction près d'un corps comptent la distance réelle au bord. Chaque corps couvre une part de chaque face, et la pression est résolue avec le mouvement des corps libres (comme l'[ADR 0031](../../../design/adr/0031-coupled-pressure-for-floating-bodies.md)).
- Pression : gradient conjugué, préconditionné par le solveur direct sans corps. Précision réglable (`with_volume_error`).
- `Flow::advance` choisit ses pas. Le critère est celui de l'air chauffé ; le débit d'une fente contre un corps y compte pour sa part libre. **Réglages propres au projet, trouvés par essais :** part de fente `0,1`, vitesse de fente bornée à 2 fois celle de l'air voisin, face fermée sous `0,02`.

**Coût mesuré** (26 décembre 2026, Ryzen 7 5800H, 6 fils) : scène `air`, 12 × 12 × 18 mailles et trois corps, 3 s en 2,8 s ; 16 × 16 × 24 à la précision maximale, 3 s en 11,7 s.

**Cas de référence** — « Grands écarts et corps dans l'air » dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `crates/physics-fluids` (`gas.rs`, `obstacle.rs`, `weighted.rs`, `heat.rs`), `crates/physics-coupling` (`Floating<Flow>`). Décision : [ADR 0035](../../../design/adr/0035-expanding-gas-and-bodies-in-air.md).

## Sources

- P. Le Quéré et al., [M2AN 39, 2005](https://www.numdam.org/item/10.1051/m2an:2005027.pdf) : équations et valeurs de référence.
- A. ten Cate et al., [Phys. Fluids 14, 2002](https://sites.ualberta.ca/~jos/pbl/phfl14p4012.pdf) : bille mesurée.
- A. Shabbir et W. George, [NASA TM 105955](https://ntrs.nasa.gov/api/citations/19930007195/downloads/19930007195.pdf) : panache turbulent mesuré, et résultats d'autres expériences.
- [arXiv 1505.07865](https://arxiv.org/pdf/1505.07865), éq. 23, et [Ladd](https://arxiv.org/pdf/comp-gas/9306005), éq. 3.5 : série de Hasimoto pour un réseau de boules. L'article d'origine (1959) n'a pas été lu.
- [arXiv 1512.05159](https://arxiv.org/pdf/1512.05159) : cylindre chaud, valeurs de Shu et Zhu. Le facteur `π/2` entre leur Nusselt et le nôtre est **déduit** des définitions ; recoupé avec Kim et al., vus dans [arXiv 2210.12620](https://arxiv.org/pdf/2210.12620).
- Traînée d'une boule et d'un cube : [ADR 0032](../../../design/adr/0032-drag-of-any-shape.md).
