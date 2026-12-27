# Écoulement incompressible sans surface libre

**Objectif.** Calculer l'écoulement d'un liquide, ou d'un gaz lent, qui remplit tout le domaine : tourbillons, conduites, cavités (jalon F1).

## Équations et unités

```text
∂u/∂t + ∇·(u u) = −∇p / ρ + ν ∇²u + g
∇·u = 0
```

| Symbole | Grandeur | Unité |
| --- | --- | --- |
| `u` | Vitesse | m/s |
| `p` | Pression, définie à une constante près (moyenne nulle) | Pa |
| `ρ` | Masse volumique, constante | kg/m³ |
| `μ`, `ν = μ / ρ` | Viscosités dynamique et cinématique | Pa·s, m²/s |
| `g` | Force de volume par unité de masse, uniforme et constante | m/s² |
| `Re = U L / ν` | Nombre de Reynolds | — |

La pression équilibre aussi `g` : elle contient la pression hydrostatique.

## Hypothèses et limites

- Fluide newtonien, masse volumique et viscosité uniformes. Vitesse petite devant celle du son : ni choc, ni onde sonore.
- **Le fluide remplit toute la boîte** : ni surface libre, ni vague ([F2](free-surface.md)), ni objet plongé ([F3](floating-bodies.md), avec surface libre seulement), ni entrée ou sortie de fluide.
- Aucun modèle de turbulence par défaut ; Smagorinsky en option ([fiche](natural-convection.md)). Une échelle plus petite que la maille n'est pas représentée ; rien n'avertit que le maillage est trop grossier.
- Température en option : voir [air chauffé](natural-convection.md).
- Grille régulière : une couche limite mince demande de raffiner partout.

## Conditions initiales et aux limites

La vitesse initiale est quelconque ; sa part à divergence non nulle est retirée. Chaque axe est :

- `Periodic` — ce qui sort rentre de l'autre côté. Avec une seule maille, c'est une direction d'invariance : `[n, m, 1]` est un problème plan ;
- `Walls` — deux parois imperméables où le fluide adhère, immobiles ou glissant dans leur plan à vitesse constante. Sans viscosité, le fluide glisse.

Aucune condition n'est à choisir pour la pression : elle découle de celles de la vitesse (Sanderse, arXiv 1909.11462, §2).

## Méthode numérique

- **Grille décalée** (Harlow et Welch) — pression au centre des mailles, chaque composante de `u` sur les faces qu'elle traverse ; volumes finis d'ordre 2. L'advection interpole les flux par simple moyenne : quand la divergence discrète est nulle, elle conserve la quantité de mouvement et l'énergie cinétique, sans amortissement artificiel (même source, éq. 8 à 13). Contrepartie : un maillage trop grossier donne des oscillations, pas un écoulement faussement lisse.
- **Parois** — la vitesse tangentielle derrière la paroi est `2 U_paroi − u`. Dans une conduite plane, l'erreur vaut exactement `G h² / (8 ν)` pour une poussée `G`.
- **Temps** — Runge-Kutta explicite d'ordre 3 de Shu et Osher, avec projection à chaque étage. La vitesse garde l'ordre du schéma. La pression aussi quand les bords ne dépendent pas du temps (Sanderse et Koren) ; elle est ici recalculée à la demande à partir de la vitesse.
- **Projection** — `∇²φ = ∇·u` est résolue directement dans la base des vecteurs propres du laplacien (cosinus entre parois, sinus et cosinus en périodique), axe par axe. Aucune itération ni tolérance ; divergence nulle aux arrondis près. Ces vecteurs propres sont vérifiés par un test, pas repris d'une source. Coût `N (nx + ny + nz)`.
- **Stabilité** — `dt ≤ √3 / √(A² + D²)`, avec `A = Σ max|uᵢ| / hᵢ` et `D = 4 ν Σ 1 / hᵢ²`. Écriture propre au projet : `A` et `D` majorent les valeurs propres de l'advection et de la viscosité linéarisées, et un test vérifie que le demi-disque de rayon `√3` est dans la région de stabilité. Un pas plus grand est refusé. La stabilité non linéaire n'est pas démontrée.

**Coût mesuré** (25 décembre 2026, Ryzen 7 5800H, release, machine non isolée, deux passages) :

| Mailles | 1 fil | 8 fils |
| --- | --- | --- |
| 128 × 128 | 14 ms par pas | 3,6 ms |
| 32³ | 23 ms | 5,3 ms |
| 64³ | 225 ms | 46 ms |
| 128³ | 3,3 s | 0,55 s |

Le temps réel n'est pas visé (SimulMax). La résolution directe demande une boîte pleine et régulière : un objet plongé ou une surface libre demanderont une autre méthode, ou celle-ci comme préconditionneur.

**Cas de référence** — voir « Fluides » dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `crates/physics-fluids`. Implémenté et vérifié ; ni affichage, ni couplage avec les corps. Décision : [ADR 0029](../../../design/adr/0029-grid-projection-for-flows.md).

## Sources

- B. Sanderse, B. Koren, *Accuracy analysis of explicit Runge-Kutta methods applied to the incompressible Navier-Stokes equations*, J. Comput. Phys. 231, 2012, p. 3041-3063 ([PDF](https://publications.tno.nl/publication/34633549/8JGX50/w12007.pdf)) : résumé, introduction et passages sur l'ordre de la pression lus ; démonstrations non relues.
- B. Sanderse, [arXiv 1909.11462](https://arxiv.org/pdf/1909.11462), *Non-linearly stable reduced-order models for incompressible flow with energy-conserving finite volume methods* : §2 lu (discrétisation, énergie, pression au bord).
- U. Ghia, K. N. Ghia, C. T. Shin, J. Comput. Phys. 48, 1982, p. 387-411 : tableau I pris dans une [transcription](https://gist.github.com/ivan-pi/3e9326d18a366ffe6a8e5bfda6353219) ; **article original non consulté**. La transcription contient au moins une valeur manifestement fausse, à `Re = 3200` (non utilisé).
- Non consultés : Harlow et Welch (1965), Shu et Osher (1988), articles d'origine des écoulements de Taylor-Green et de Beltrami. Ces deux solutions se vérifient en les reportant dans les équations, et la convergence vers elles le confirme.
