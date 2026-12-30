# Aimants, fer et courants

**Objectif.** Calculer le champ des aimants et des courants, la force qu'il exerce, et le courant que donne un métal en mouvement. Module : `crates/physics-electromagnetism/src/magnet.rs` ; bac à sable : `apps/sandbox/src/scene/magnetism.rs`, scènes `aimant`, `bobine` et `roue`. Décisions : [ADR 0048](../../../design/adr/0048-magnetism-without-special-parts.md), [ADR 0049](../../../design/adr/0049-coils-eddies-and-wheel.md), [ADR 0050](../../../design/adr/0050-arcs-memory-and-fast-braking.md), [ADR 0051](../../../design/adr/0051-lone-plates-and-group-braking.md), [ADR 0052](../../../design/adr/0052-shared-momentum-and-finer-iron.md).

## Équations

- **Champ** : `B = µ₀ (H + M)`. `B` : induction, en T ; `H` : champ, en A/m ; `M` : aimantation, en A/m ; `µ₀` = 4π·10⁻⁷ T·m/A.
- **Aimant** : `M = B_r / µ₀`, constante, le long de son plus petit côté. Rémanence `B_r` : 1,30 T (néodyme), 0,385 T (ferrite). Champ d'un pavé : formule exacte.
- **Fer, acier, fonte, nickel, cobalt** : `M = χ H`, avec `χ` = 1 000, bornée par la saturation (2,15 T pour le fer).
- **Mémoire du fer** : l'aimantation ne change que si le champ s'écarte de plus de `H_c` de celui qui la maintient (modèle de Bergqvist à un seuil). Coercivité `H_c`, en A/m : fer et nickel 100, acier 400, fonte 500, cobalt 800, acier CR-MO 2 400. Une longue tige trempée reste aimantée ; un cube se désaimante par son propre champ.
- **Courant** : champ de Biot et Savart, chaque maille du conducteur étant un bout de fil droit.
- **Force sur un conducteur** : `F = I L × B`. L'aimant ou le conducteur d'en face reçoit l'opposé.
- **Force entre aimants et fer** : charges magnétiques des faces d'un bloc, `M · n`, dans le champ de l'autre.
- **Tension due au mouvement** : `E = v × B`, `v` étant la vitesse du métal par rapport à l'aimant.
- **Courants de Foucault** : la même tension fait tourner des courants dans un métal isolé. L'aimant qui les crée est freiné ; le travail perdu devient chaleur dans le métal.
- **Courants de Foucault rapides** : leur propre champ réduit la tension, `E = v × B(aimant + courants)`. Au-delà d'une vitesse `w = 2 / (µ₀ σ e)`, `e` étant l'épaisseur de la plaque, le freinage baisse et l'aimant est soulevé (Reitz).
- **Plaque isolée près d'un courant qui change** : `E = −∂A/∂t`, `A` étant le potentiel vecteur (V·s/m) des circuits, du fer et des courants de la plaque elle-même. Elle est repoussée quand le courant s'établit.
- **Chaleur** : au-dessus de sa température de Curie, un aimant perd son aimantation pour de bon ; le fer n'est plus attiré tant qu'il est chaud.

## Méthode numérique

- Fer coupé en blocs d'aimantation uniforme, coupés sous les bords de l'aimant, où l'aimantation change d'un coup (méthode des moments), itérations de Gauss-Seidel.
- Deux pièces collées se recouvrent de quelques centièmes de millimètre. Le champ changeant de sens au passage d'une face, un point rentré est ramené à la surface.
- Hors contact, la force est limitée à ce qui déplace la pièce de 4 mm par pas. Au contact, la limite monte de 20 % par pas jusqu'à 10 cm par pas (près de 150 fois le poids), mais seulement si trois points au moins se touchent, ou si l'une des pièces est une boule ou un cylindre couché : par une arête, la pièce bascule encore, et une force trop forte la ferait passer au travers. Une arête est tenue comme une face si les deux pièces ne bougent plus l'une par rapport à l'autre depuis 30 pas (1 mm, 0,02 rad) et si l'une est fixe ou dix fois plus lourde que l'autre.
- Freinage : linéaire en vitesse, donc calculé en implicite pour les six mouvements de l'aimant à la fois, vus des métaux ; si ceux-ci sont libres, leur corps reçoit l'opposé. Jusqu'à quatre couples aimant et métal qui partagent un corps sont résolus ensemble. Un amortissement calculé mouvement par mouvement faisait basculer l'aimant dans le tube.
- Une forme ronde ou percée est coupée en morceaux qui suivent sa matière.
- Plaque isolée : pas implicite, résolu par itérations, suivi jusqu'à ce que ses courants passent sous 1 A.
- Un freinage de moins de 0,1 m/s², borné par `σ B² v` et la masse de la plus légère des deux pièces, n'est pas calculé.
- Un bloc lointain est vu comme un dipôle : 7 % d'erreur au plus sur son champ.
- Calcul refait si une pièce bouge de 20 µm, ou tous les 12 pas quand un courant change.

## Hypothèses et limites

- Foucault : la plaque isolée n'agit pas en retour sur le circuit voisin, et rien n'y naît à moins de 10 A ou à plus de 12 cm. Leur propre champ est ignoré dans un circuit alimenté.
- Freinage rapide : juste à 10 % près à la vitesse `w`, 24 % trop fort à `3 w`, une fois et demie à `10 w`. Calculé dans 600 mailles au plus, les pièces les plus rapides d'abord.
- Au-delà de quatre couples qui se freinent, chaque corps l'est à part : dans un grand tas, par exemple.
- Mémoire du fer : un seul seuil, et la chaleur perdue à chaque cycle, d'un millième de degré environ, n'est pas comptée. Sous 0,05 T en moyenne, l'aimantation gardée n'attire rien.
- Deux pièces qui se touchent par une arête ou un coin, et qui bougent encore ou sont de masses proches, gardent la limite de 4 mm par pas : au plus 6 fois le poids de la plus légère.
- Fer coupé grossièrement : force 21 % trop faible à 0,5 mm d'une plaque, 15 % à 3 mm, 8 à 10 % au-delà de 1 cm, jusqu'à deux pièces de fer, et pour les deux plus proches grandes plaques quel que soit le nombre. Avec plus de deux pièces, les autres sont coupées grossièrement, ou pas du tout : force nettement plus faible. Couper plus finement qu'aujourd'hui empire le résultat (0,69 au lieu de 0,79 à 0,5 mm) : les blocs deviennent trop plats. Dix pièces attirées au plus, les plus proches.
- Au contact, un aimant ne retient pas plus de près de 150 fois le poids de la plus légère des deux pièces, alors qu'un petit néodyme réel tient plusieurs centaines de fois le sien. Sans cette borne, un tas d'aimants et d'acier relançait des pièces à plus de 1 m/s après 9 s, sur 3 départs sur 8 ; avec elle, sur aucun.
- Limite de 4 mm par pas : la vitesse d'un aimant qui saute sur l'acier est sous-estimée.

## Vérification

`crates/physics-electromagnetism/tests/magnets.rs` et les essais de `scene/magnetism.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Aimants et courants ».

## Sources

- Champ d'un pavé : Joseph et Schlömann, *J. Appl. Phys.* 36, 1965, non consulté ; cité par [James et al.](https://arxiv.org/abs/2501.18604), lu par extrait. La formule est vérifiée par ses propriétés (cas de référence).
- Aimants : [supermagnete](https://www.supermagnete.de/eng/data_table.php), [aimants au néodyme](https://en.wikipedia.org/wiki/Neodymium_magnet).
- [Températures de Curie](https://en.wikipedia.org/wiki/Curie_temperature) ; [saturation](https://en.wikipedia.org/wiki/Saturation_(magnetic)). Saturations de la fonte et de l'acier : ordres de grandeur, de mémoire.
- Mémoire du fer : modèle de Bergqvist, 1997, non consulté, décrit par [arXiv 1605.08748](https://arxiv.org/pdf/1605.08748) ; [coercivités](https://en.wikipedia.org/wiki/Coercivity) du fer, du nickel et du cobalt ; acier trempé : [Eng-Tips](https://www.eng-tips.com/threads/sae-4140-steel-coercive-force.317669), un forum, valeurs indicatives ; fonte grise : 557 à 716 A/m si elle est perlitique, 199 à 279 si elle est ferritique ([steel-foundry](https://www.steel-foundry.com/blog/magnetic-properties-of-grey-cast-iron), un fondeur) ; acier courant : moins de 800 A/m ([guide de contrôle non destructif](https://open-exam-prep.com/study-guides/asnt-ndt-iii-mt/magnetization-principles-physics/hysteresis-bh-curve), extrait), 400 étant un choix dans cette plage.
- Freinage rapide : Reitz, *J. Appl. Phys.* 41, 1970 ([notice](https://scilit.net/publications/f5ea6b953c9330c075a1ec072cd7321b)) ; formule de `w` retrouvée par le calcul, non lue dans l'article.
- Torsion d'un barreau carré, pour vérifier les courants de Foucault : Prandtl, de mémoire.
