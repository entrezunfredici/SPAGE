# Gaz et eau enfermés entre des pièces

**Objectif.** Que l'air et l'eau pris dans n'importe quelle boîte construite par le joueur chauffent, bouillent, poussent les parois et fuient, sans pièce spéciale.

## Gaz

Une seule pression `p` (Pa) et une seule température `T` (K) par volume `V` (m³), avec `p V = m r T`. À chaque pas `dt` :

1. **Compression** sans chaleur : `p V^γ` constant, de l'ancien volume au nouveau.
2. **Parois** : chacune, à `T_i`, donne `h A_i (T_i − T)`, avec `h` = 10 W/(m²·K). Solution exacte pendant le pas ; la chaleur reçue par le gaz est retirée des pièces.
3. **Fuite** par une aire `a` (m²) : débit isentropique jusqu'au col, multiplié par 0,61, limité à la vitesse du son. Le gaz qui passe emporte son enthalpie.
4. **Poussée** `(p − p₀) A` sur chaque morceau de paroi, avec `p₀` = 101 325 Pa, avant que les pièces n'avancent. L'air qui rebondit sous une masse `M` a la pulsation `ω² = γ p A² / (M V)` ; le schéma est stable si `ω dt < 2`.

## Trouver le volume

- Une grille remplit le vide à partir des pièces posées ou chauffées. Si le remplissage sort, le volume est ouvert.
- Une maille est franchissable si son centre est à plus d'une demi-maille de tout solide : une paroi mince n'est jamais traversée.
- Les mailles du bord comptent pour leur part libre `0,5 + d/h` (`d` : distance à la paroi, `h` : maille). L'aire est la dérivée du volume : le travail reçu par les pièces est celui du gaz.
- La somme des forces et celle des moments sont annulées par la plus petite retouche.
- Fente : (jeu − 2 mm) × longueur d'arête. Les 2 mm sont l'épaisseur d'un joint supposé.
- Tant que les pièces ont bougé de moins d'une demi-maille, le volume change de ce que ses faces balaient. Il est mesuré à nouveau au-delà, et au moins tous les cinq pas si une paroi bouge. Une pièce proche qui ne borde pas le volume (un volant) ne compte qu'une fois tous les cinq pas : elle n'y entre pas sans déplacer une paroi. Une nouvelle mesure reprend de la précédente les mailles dont aucun corps voisin n'a bougé : même résultat, au bit près.

## Eau enfermée

Air (`m_a`), vapeur (`m_v`) et liquide (`m_l`) à une seule température `T`, à l'équilibre :

- La vapeur est à la pression d'équilibre `p_s(T)` ([états de la matière](states-of-matter.md)) tant qu'il reste du liquide. Pression totale : `(m_a r_a + m_v r_v) T / V_g`, avec `V_g` le volume laissé par le liquide.
- Énergie : `m_a c_va T + (m_v + m_l) c_l (T − 273,15) + m_v (L(T) − r_v T)`, avec `L(T) = L(373,15) + (c_pv − c_l)(T − 373,15)`, `c_l` = 4 190 et `c_pv` = 1 900 J/(kg·K). À chaque pas, `T` est cherchée pour que ce total soit exact.
- Mêmes étapes que le gaz sec : travail à la pression moyenne du pas, chaleur des parois, fuite du mélange d'air et de vapeur.
- **Condensation** sur une paroi plus froide que l'eau : `h` = 284 (`x`) W/(m²·K), avec `x` le rapport des masses de vapeur et d'air (partie `50 x` BTU/(h·ft²·°F) de la formule de Tagami).
- L'ébullition n'a pas de règle propre : l'eau bout quand `p_s(T)` atteint la pression du dehors et que la vapeur peut sortir ou pousser.

Dans le jeu :

- L'eau versée au jet passe dans le volume quand il se ferme, et retourne au sol quand il s'ouvre, en gardant au plus 99 °C.
- Paroi sous le niveau de l'eau : échange de 1 000 W/(m²·K), réduit pour les isolants, et poids de l'eau.
- Un volume qui s'ouvre avec plus de 0,2 bar de surpression souffle : [explosion](../fluid-dynamics/blast-waves.md) d'énergie `(p − p₀) V_g / (γ − 1)`, plus le travail de l'eau surchauffée qui se vaporise en se détendant sans échange de chaleur jusqu'à `p₀`.
- Eau sous le niveau d'une fente : elle sort à `√(2 (p − p₀)/ρ + 2 g h)`, sur 0,61 fois l'aire.
- Pièce libre entière dans le volume : poussée d'Archimède de sa part mouillée et traînée.
- Joint d'une pièce qui glisse : frottement `0,1 × (1 bar + surpression)` sur 2 mm de haut le long de ses fentes.
- Gaz trop raide pour le pas (`(ω dt)²` > 1,5, volume presque plein sous une pièce légère) : le gaz reçoit le volume qui manque.

- Fente entre deux volumes : même débit d'orifice que vers le dehors, jamais au-delà de l'égalité des pressions ; l'eau passe si la fente est sous son niveau. Vue des deux côtés, elle compte une fois, par son col.
- Réunion : masses, volumes et énergies s'ajoutent. Séparation : même température et même pression des deux côtés.
- Clapet entre deux volumes : poussé par la différence de leurs pressions sur le trou.

## Limites

- Pression uniforme : les pièces vont bien moins vite que le son.
- Joint supposé de 2 mm : il comble autant de chaque fente. Son serrage d'un bar est supposé.
- Recherche avec des mailles de 5, 2,5, 10 puis 20 cm : volumes de 5 cm de large à plusieurs centaines de m³. Une ouverture de plus de 20 cm ouvre le volume ; moins, c'est une fente dès que la maille choisie est plus grande qu'elle.
- Air sec d'un volume qui s'ouvre : remplacé par celui du dehors.
- Un piston court se coince sous une charge de travers, comme un tiroir, sauf en PTFE (frottement de 0,05 contre 0,5).
- Équilibre immédiat entre liquide et vapeur ; vapeur parfaite ; masse volumique du liquide constante. Bon jusqu'à 20 bar environ.
- Le liquide n'a ni vagues ni inertie : sa surface reste plate.
- La formule de Tagami vient de grandes enceintes de réacteurs, pas de petites boîtes.
- Un clapet posé dedans, sur un trou vers le dehors, n'est pas plaqué par la pression.
- Rien dans le bassin ou la vitrine d'une scène, dont un autre calcul s'occupe. Pas de combustion enfermée.
- La chaleur entre dans une pièce 30 fois plus vite qu'en vrai, sauf si le joueur choisit la vitesse réelle dans le menu (voir [feu](../chemistry/fire.md)) ; l'air et l'eau enfermés suivent le temps du jeu.

## Cas de référence

[Gaz enfermé](../../../validation/reference-cases.md#gaz-enfermé).

## Sources

[NASA 2012, énergie d'une explosion de chaudière](https://ntrs.nasa.gov/api/citations/20120014185/downloads/20120014185.pdf) (travail isentropique) ; [Slaughterbeck, IN-1388](https://www.osti.gov/servlets/purl/4126978) (condensation, Tagami) ; [tables de vapeur](https://openlab.citytech.cuny.edu/mech2430/files/2021/03/SteamTables.pdf) (détente) ; [orifices](https://engines.egr.uh.edu/sites/engines/files/talks/VelocityCoefficients.pdf) (0,61, lu par son résumé).

Écrit de mémoire, sans source relue : lois du gaz parfait, débit d'un col sonique, serrage du joint, ordres de grandeur de `h`, chaleurs massiques de l'eau et de la vapeur, valeurs des tables de vapeur citées par les tests, densité, résistance et frottement du PTFE. Les pressions d'équilibre viennent des formules IAPWS, déjà vérifiées.

## Code

`crates/physics-thermal/src/enclosed.rs` (gaz) et `steam.rs` (eau), `crates/physics-coupling/src/cavity.rs` (volumes), `apps/sandbox/src/scene/chamber.rs` (jeu). Implémenté.
