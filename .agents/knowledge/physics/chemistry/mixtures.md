# Acides, bases, précipités, gaz et métaux qui brûlent

**Objectif.** Dire vers quoi va un mélange dans l'eau : pH, solide formé ou dissous, gaz dégagé, chaleur. Module : `crates/physics-chemistry` (`change.rs`, `solution.rs`, `dissolution.rs`, `metal_fire.rs`) ; scène `melange`. Décision : [ADR 0043](../../../design/adr/0043-mixtures-corrosion-and-alkali-blasts.md).

## Équations

- **Réaction** (`Change`) : atomes et charges sont vérifiés, sinon elle est refusée. `ln K = −ΔG / (R T)`, chaleur `−ΔH`.
- **Équilibre** : `Σ νᵢ ln aᵢ = ln K` pour chaque réaction possible, avec `a = c` (mol/L) pour un corps dissous et 1 pour l'eau, un gaz sous 1 bar ou un solide présent.
- **pH** : `−log₁₀ [H⁺]`.
- **Métal qui brûle** (`Change::burning`) : chaleur de formation de l'oxyde. Magnésium 601,7 kJ/mol, aluminium 837,9.

## Réactions trouvées par le calcul

Le solveur part de la table des 153 composés (`Compound::ALL`) et en déduit les réactions par bilan des atomes et des charges :

- chaque solide, gaz ou ion complexe se sépare en ions de base (35 ions) ;
- 16 couples rapides échangent des électrons (permanganate, eau de Javel, fer, cuivre, iode…) ;
- un métal donne du dihydrogène dans l'eau : lithium, sodium, potassium et calcium toujours, les autres sous pH 4, l'aluminium aussi au-dessus de pH 12. **Ces seuils sont choisis** : l'équilibre seul dissoudrait le fer dans l'eau pure, ce qui est en réalité très lent.

## Vitesses

Entre corps dissous, acides, bases et précipités réagissent presque aussitôt : ils sont pris à l'équilibre. Un solide en grains prend du temps (`Dissolving`) :

- **Apport d'acide** vers un grain immobile de rayon `r` : `D c / r`, avec `D` = 9,31e-9 m²/s pour H⁺ et 1,29e-9 pour l'acide acétique. Il en faut deux par mole de solide.
- **Calcaire** : la surface freine aussi, `5,1e-4 [H⁺] + 3,45e-7 [CO₂] + 1,17e-6` mol/(m²·s), concentrations en mol/m³. Seul le terme en H⁺ est limité par l'apport d'acide.
- **Zinc** : supposé réagir dès que l'acide arrive ; c'est un maximum.

## Métaux qui prennent feu

En général, un bloc de métal ne brûle pas. Il continue seul seulement si la chaleur qu'il garde dépasse celle qu'il perd à sa température d'inflammation `T` : `½ q > ε σ (T⁴ − T₀⁴) + h (T − T₀)`.

- `q` : l'air apporte 0,163 mol/(m²·s) de dioxygène. Valeur tirée des feux de sodium mesurés (27 kg/(m²·h) en moyenne), étendue aux autres métaux.
- La part gardée, une moitié, est un choix ; le résultat ne change pour aucun métal entre 0,3 et 0,9.

| Métal | `T` (K) | Gardé (kW/m²) | Perdu (kW/m²) | Brûle seul |
| --- | --- | --- | --- | --- |
| Lithium | 453 | 97 | 4 | oui |
| Sodium | 500 | 42 | 6 | oui |
| Magnésium | 923 (fusion) | 98 | 46 | oui |
| Zinc | 1 180 (ébullition) | 57 | 112 | non |
| Cuivre | 1 358 (fusion) | 26 | 189 | non |
| Fer, acier | 1 811 (fusion) | 45 | 571 | non |
| Aluminium | 2 327 (fusion de l'oxyde) | 91 | 1 527 | non |

**En poudre**, un grain brûle s'il reçoit plus qu'il ne perd par rayonnement et dans l'air autour. Limite calculée : environ 1,6 mm pour l'aluminium, 2,2 mm pour le fer. Le cuivre est écarté par la mesure, pas par le calcul.

- Durée d'un grain d'aluminium : `t = 7,35e-6 d^1,8 / (T^0,2 p^0,1 X)`, `d` en µm, `X` part de dioxygène.
- Autres métaux : même apport d'oxygène, donc durée à un facteur 2 près (magnésium de 120 µm : 29,6 ms, mesuré 16,8).

**Eau sur un métal en feu** : `Mg + H₂O → MgO + H₂`, 359,9 kJ/mol. La vapeur brûle le métal, au plus aussi vite que l'air peut l'amener ; toute l'eau bout et refroidit. Peu d'eau attise le magnésium, plus de 0,074 kg/(m²·s) l'éteint.

## Méthode numérique

L'enthalpie libre du mélange n'a qu'un minimum. Chaque réaction est portée tour à tour à son équilibre, par dichotomie. Avant chaque tour, les réactions sont combinées pour former les corps les plus rares à partir des plus abondants (méthode VCS de Smith et Missen) ; sans cela, l'ammoniaque ou la craie ne convergent pas. Arrêt quand plus rien ne bouge de `1e-10`.

## Hypothèses et limites

- **Hors de la table des composés, rien ne réagit** : pas de chimie organique au-delà de l'acide acétique. Une réaction particulière s'ajoute avec `Solution::with_change`.
- Seuls le calcaire et le zinc ont une vitesse. Une autre réaction possible mais lente est donnée comme faite.
- Activité égale à la concentration ; eau en excès ; température tenue. L'échauffement affiché est la chaleur divisée par la capacité de l'eau.
- Les gaz restent au-dessus de l'eau sous 1 bar, chacun comme s'il était seul.
- Métal en feu : flamme et fumée dessinées ; le bloc garde sa forme au lieu de couler ; il ne chauffe pas l'air ni ses voisins. La vapeur est supposée ne pas chasser l'air.
- Nuage de poussière : chaque grain brûle seul ; l'explosion du nuage n'est pas calculée.
- Comme pour le bois, la chaleur et la combustion d'une pièce vont 30 fois plus vite qu'en vrai.

## Vérification

`crates/physics-chemistry/tests/{mixtures,salts,fires}.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Mélanges, corrosion et batteries ».

## Sources

- Tables NBS, comme pour l'[oxydoréduction](redox.md).
- [Sandia, SAND2007-6332](https://www.osti.gov/servlets/purl/946583) : vitesse des feux de sodium (20 à 40 kg/(m²·h)) et températures d'inflammation, de 393 à 733 K selon l'essai ; 500 K retenu.
- [NOAA, lithium](https://cameochemicals.noaa.gov/chemical/999) : inflammation vers 180 °C, surface propre. [NOAA, magnésium](https://cameochemicals.noaa.gov/chemical/6949) : ruban et copeaux vers 510 °C ; le bloc est pris à sa fusion.
- Plummer, Wigley et Parkhurst (1978), calcaire : article non consulté ; ses trois constantes sont recoupées avec un [article qui les reprend](https://arxiv.org/pdf/2501.05225). Les coefficients de diffusion sont de mémoire.
- [OpenStax, *Chemistry 2e*, annexe J](https://openstax.org/books/chemistry-2e/pages/j-solubility-products) : 21 produits de solubilité de comparaison. Les enthalpies libres des hydroxydes de cuivre, de plomb et d'aluminium en viennent.
- [Huang et al., 2009](https://www.yang.gatech.edu/publications/Journal/C&F%20(2009,%20Huang).pdf) : durée des grains d'aluminium.
- [Chozev et Kol, 1985](https://apps.dtic.mil/sti/tr/pdf/ADA159161.pdf), grain de magnésium ; [NIOSH, poussières de métaux](https://stacks.cdc.gov/view/cdc/219679) ; [essais de la FAA, magnésium et eau](https://www.fire.tc.faa.gov/pdf/AR11-13.pdf) : lus par extraits.
- De mémoire, vérifiés par les tests : pKa et produits de solubilité des manuels, principe de la méthode VCS.
