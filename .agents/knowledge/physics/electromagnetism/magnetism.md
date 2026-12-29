# Aimants, fer et courants

**Objectif.** Calculer le champ des aimants et des courants, la force qu'il exerce, et le courant que donne un métal en mouvement. Module : `crates/physics-electromagnetism/src/magnet.rs` ; bac à sable : `apps/sandbox/src/scene/magnetism.rs`, scènes `aimant`, `bobine` et `roue`. Décisions : [ADR 0048](../../../design/adr/0048-magnetism-without-special-parts.md), [ADR 0049](../../../design/adr/0049-coils-eddies-and-wheel.md), [ADR 0050](../../../design/adr/0050-arcs-memory-and-fast-braking.md).

## Équations

- **Champ** : `B = µ₀ (H + M)`. `B` : induction, en T ; `H` : champ, en A/m ; `M` : aimantation, en A/m ; `µ₀` = 4π·10⁻⁷ T·m/A.
- **Aimant** : `M = B_r / µ₀`, constante, le long de son plus petit côté. Rémanence `B_r` : 1,30 T (néodyme), 0,385 T (ferrite). Champ d'un pavé : formule exacte.
- **Fer, acier, fonte, nickel, cobalt** : `M = χ H`, avec `χ` = 1 000, bornée par la saturation (2,15 T pour le fer).
- **Mémoire du fer** : l'aimantation ne change que si le champ s'écarte de plus de `H_c` de celui qui la maintient (modèle de Bergqvist à un seuil). Coercivité `H_c`, en A/m : fer et nickel 100, acier 400, fonte 500, cobalt 800, acier CR-MO 1 500. Une longue tige trempée reste aimantée ; un cube se désaimante par son propre champ.
- **Courant** : champ de Biot et Savart, chaque maille du conducteur étant un bout de fil droit.
- **Force sur un conducteur** : `F = I L × B`. L'aimant ou le conducteur d'en face reçoit l'opposé.
- **Force entre aimants et fer** : charges magnétiques des faces d'un bloc, `M · n`, dans le champ de l'autre.
- **Tension due au mouvement** : `E = v × B`, `v` étant la vitesse du métal par rapport à l'aimant.
- **Courants de Foucault** : la même tension fait tourner des courants dans un métal isolé. L'aimant qui les crée est freiné ; le travail perdu devient chaleur dans le métal.
- **Courants de Foucault rapides** : leur propre champ réduit la tension, `E = v × B(aimant + courants)`. Au-delà d'une vitesse `w = 2 / (µ₀ σ e)`, `e` étant l'épaisseur de la plaque, le freinage baisse et l'aimant est soulevé (Reitz).
- **Chaleur** : au-dessus de sa température de Curie, un aimant perd son aimantation pour de bon ; le fer n'est plus attiré tant qu'il est chaud.

## Méthode numérique

- Fer coupé en blocs d'aimantation uniforme, plus fins près de l'aimant (méthode des moments), itérations de Gauss-Seidel.
- Deux pièces collées se recouvrent de quelques centièmes de millimètre. Le champ changeant de sens au passage d'une face, un point rentré est ramené à la surface.
- Hors contact, la force est limitée à ce qui déplace la pièce de 4 mm par pas. Au contact, la limite monte de 20 % par pas jusqu'à disparaître, mais seulement si trois points au moins se touchent : par une arête, la pièce bascule encore, et une force trop forte la ferait passer au travers.
- Freinage : linéaire en vitesse, donc calculé en implicite pour les six mouvements de l'aimant à la fois, vus des métaux ; si ceux-ci sont libres, leur corps reçoit l'opposé. Un amortissement calculé mouvement par mouvement faisait basculer l'aimant dans le tube.
- Une forme ronde ou percée est coupée en morceaux qui suivent sa matière.
- Un bloc lointain est vu comme un dipôle : 7 % d'erreur au plus sur son champ.
- Calcul refait si une pièce bouge de 20 µm, ou tous les 12 pas quand un courant change.

## Hypothèses et limites

- Foucault : seulement ceux nés d'un mouvement, pas ceux nés d'un courant variable dans une plaque isolée. Leur propre champ est ignoré dans un circuit alimenté.
- Freinage rapide : 8 à 16 % trop fort à la vitesse `w` selon la finesse des mailles, près de deux fois trop fort à `3 w`.
- Deux aimants métalliques, ou plus de deux corps libres, gardent un freinage simplifié.
- Mémoire du fer : un seul seuil, et la chaleur perdue à chaque cycle n'est pas comptée. Sous 0,05 T en moyenne, l'aimantation gardée n'attire rien.
- Deux pièces qui ne se touchent que par un point ou une ligne gardent la limite de 4 mm par pas : au plus 58 fois le poids de la plus légère.
- Fer coupé grossièrement : 6 à 14 % d'écart avec la théorie, davantage au-delà de deux pièces. Dix pièces attirées au plus, les plus proches.
- Limite de 4 mm par pas : la vitesse d'un aimant qui saute sur l'acier est sous-estimée.

## Vérification

`crates/physics-electromagnetism/tests/magnets.rs` et les essais de `scene/magnetism.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Aimants et courants ».

## Sources

- Champ d'un pavé : Joseph et Schlömann, *J. Appl. Phys.* 36, 1965, non consulté ; cité par [James et al.](https://arxiv.org/abs/2501.18604), lu par extrait. La formule est vérifiée par ses propriétés (cas de référence).
- Aimants : [supermagnete](https://www.supermagnete.de/eng/data_table.php), [aimants au néodyme](https://en.wikipedia.org/wiki/Neodymium_magnet).
- [Températures de Curie](https://en.wikipedia.org/wiki/Curie_temperature) ; [saturation](https://en.wikipedia.org/wiki/Saturation_(magnetic)). Saturations de la fonte et de l'acier : ordres de grandeur, de mémoire.
- Mémoire du fer : modèle de Bergqvist, 1997, non consulté, décrit par [arXiv 1605.08748](https://arxiv.org/pdf/1605.08748) ; [coercivités](https://en.wikipedia.org/wiki/Coercivity) du fer, du nickel et du cobalt ; aciers et fonte de mémoire.
- Freinage rapide : Reitz, *J. Appl. Phys.* 41, 1970 ([notice](https://scilit.net/publications/f5ea6b953c9330c075a1ec072cd7321b)) ; formule de `w` retrouvée par le calcul, non lue dans l'article.
- Torsion d'un barreau carré, pour vérifier les courants de Foucault : Prandtl, de mémoire.
