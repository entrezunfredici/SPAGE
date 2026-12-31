# Cas de référence de la V0.1

Les chiffres ci-dessous sont calculés à partir de solutions analytiques et de la mise à jour d'Euler semi-implicite. Les seuils s'appliquent aux scénarios indiqués. Les cas de translation et d'entrées invalides sont automatisés dans `crates/physics-dynamics/tests/` et `apps/simulation-cli/tests/`. L'oscillateur et la traînée sont automatisés dans `crates/physics-dynamics/tests/`, fichiers `harmonic_oscillator.rs`, `drag.rs`, `sphere_drag.rs`, `buoyancy.rs`, `flotation.rs`, `integrators.rs`, `multi_body.rs`, `collisions.rs` et `rotation.rs`.

## Conditions communes

Le référentiel est cartésien, avec `+z` vers le haut. Une particule de masse `1 kg` démarre à `t = 0 s` et évolue sans contact ni traînée. La gravité des cas concernés vaut `9.81 m/s²`. Comparer les valeurs en `f64` à l'indice prévu, composante par composante. Pour ces horizons et amplitudes, les marges absolues proposées sont `1e-10 m` en position, `1e-10 m/s` en vitesse et `1e-12 s` en temps. Les marges couvrent les arrondis autour des valeurs attendues. Les écarts de discrétisation verticaux sont vérifiés séparément.

## Mouvement libre

- **Entrées** — force nulle, `r₀ = (1, -2, 3) m`, `v₀ = (-2, 0.5, 4) m/s`, `h = 0.02 s`, `N = 50`.
- **À 1 s** — `r = (-1, -1.5, 7) m` et `v = (-2, 0.5, 4) m/s`. Comparer chaque composante à la solution exacte `r₀ + t v₀` et `v₀`.

## Chute libre et convergence

- **Entrées** — `r₀ = (0, 0, 30) m`, `v₀ = (0, 0, 0) m/s`, `T = 2 s`.
- **Solution continue** — `z(T) = 10.38 m`, `v_z(T) = -19.62 m/s`, position et vitesse horizontales nulles.
- **Contrôle** — vérifier les composantes de vitesse et la position horizontale. Pour la position verticale, comparer l'écart signé `z_num - z(T)` à la valeur de la table, avec la marge d'arrondi.

| Pas `h` (s) | Nombre de pas | Écart vertical signé attendu (m) |
| --- | ---: | ---: |
| 0.02 | 100 | -0.1962 |
| 0.01 | 200 | -0.0981 |
| 0.005 | 400 | -0.04905 |

Vérifier que le rapport entre deux erreurs absolues successives appartient à `[1.99, 2.01]`. Rejouer le cas à `h = 0.01 s` avec `m = 3 kg` pour contrôler que la trajectoire sous gravité seule est indépendante de la masse.

## Projectile et export

- **Entrées** — `r₀ = (1, 2, 10) m`, `v₀ = (4, -3, 5) m/s`, `h = 0.01 s`, `N = 100`.
- **Solution continue à 1 s** — `r = (5, -1, 10.095) m` et `v = (4, -3, -4.81) m/s`.
- **Écart vertical attendu** — `-0.04905 m`, soit `z_num = 10.04595 m`. Appliquer les marges communes aux composantes et au temps.
- **Contrôle CLI** — relire l'en-tête défini dans la [boucle de simulation](../design/simulation-loop.md), puis les 101 lignes de données attendues. Vérifier les indices consécutifs, le temps `n × h`, les conditions initiales à l'indice 0 et le résultat numérique à l'indice 100.

## Oscillateur harmonique

Voir la [fiche](../knowledge/physics/mechanics/harmonic-oscillator.md). Les marges communes ci-dessus ne s'appliquent pas à ce cas.

- **Entrées** — `m = 1 kg`, `k = 4π² N/m` (`ω = 2π rad/s`, période `1 s`), `x₀ = 1 m`, `v₀ = 0 m/s`.
- **Convergence au quart de période** (`t = 0.25 s`, solution continue `x = 0 m`, `v = -2π m/s`) — mesurer `e = √((x - x_ref)² + ((v - v_ref)/ω)²)`.

| Pas `h` (s) | Nombre de pas | Erreur `e` (m) |
| --- | ---: | ---: |
| 0.01 | 25 | 0.031694 |
| 0.005 | 50 | 0.015775 |
| 0.0025 | 100 | 0.007870 |

Chaque erreur est attendue à `1e-6 m` près, et le rapport entre deux erreurs successives dans `[1.95, 2.05]`.

- **Énergie** (`h = 0.01 s`, `10 000` pas) — l'écart relatif maximal `|E - E₀| / E₀` reste inférieur à `0.035` (environ `0.0324` calculé).
- **Grandeur conservée** — sur le même essai, `E - ½ h k x v` varie de moins de `1e-10` en relatif.

Ces valeurs viennent d'un calcul indépendant en Python (flottants double précision) du 26 novembre 2026, fait avant l'implémentation dans le moteur.

## Traînée

Voir la [fiche](../knowledge/physics/mechanics/drag.md). Traînée quadratique, `m = 1 kg`, `c = 0.1 kg/m`. Les écarts sont signés (`numérique - exact`), en position (m) et en vitesse (m/s), sur l'axe du mouvement.

- **Chute** — `z₀ = 30 m`, au repos, `T = 2 s`. Exact : `z ≈ 16.933886 m`, `v_z ≈ -9.534646 m/s`.
- **Freinage** — sans gravité, `v₀ = 20 m/s`, `T = 1 s`. Exact : `x = 10 ln 3 m`, `v = 20/3 m/s`.

| Cas | `h = 0.02 s` | `h = 0.01 s` | `h = 0.005 s` |
| --- | --- | --- | --- |
| Chute : position / vitesse | -0.142807 / -0.018730 | -0.071402 / -0.009380 | -0.035701 / -0.004694 |
| Freinage : position / vitesse | -0.256221 / -0.098735 | -0.127427 / -0.049094 | -0.063546 / -0.024480 |

Chaque écart est attendu à `1e-6` près et le rapport entre deux écarts successifs dans `[1.95, 2.05]`. Valeurs calculées en Python le 27 novembre 2026, avant l'implémentation.

- **Direction** — pour `v = (3, -4, 12) m/s` : `F = -1.3 v`, à `1e-12 N` près.
- **Stabilité** — `h = 1 s`, `v₀ = 1 m/s`, sans gravité, 4 pas, avec `c` choisi pour le rapport voulu : `|v| < 0.1` si `h c |v₀| / m = 1.5`, `|v| > 1e3` s'il vaut `2.5`.

## Traînée d'une sphère

Voir la [fiche](../knowledge/physics/mechanics/drag.md). Fluide d'essai : `ρ = 1.2 kg/m³`, `μ = 1.8e-5 Pa·s` (ordre de grandeur de l'air).

- **Coefficient** — à `Re = 1e-6, 0.1, 1, 200, 1e4, 2e5`, `C_D` suit la corrélation à `1e-9` en relatif. À `Re = 200`, la valeur `0.7905400398000133` est celle publiée par la bibliothèque `fluids`.
- **Stokes** — `d = 1 µm`, `v = 1 µm/s` : force égale à `-3π μ d v` à `1e-5` en relatif. Force nulle au repos.
- **Vitesse limite** (`1e-9` en relatif), sous `g = 9.81 m/s²` :

| Objet | Masse | Diamètre | Vitesse limite (m/s) | `Re` |
| --- | --- | --- | ---: | ---: |
| Gouttelette d'eau | sphère à 1000 kg/m³ | 10 µm | 0.003020910 | 0.002 |
| Goutte d'eau | sphère à 1000 kg/m³ | 1 mm | 3.914167 | 261 |
| Balle de ping-pong | 2.7 g | 4 cm | 8.917788 | 23 800 |

- **Transitoire** — balle de ping-pong depuis 30 m, `T = 2 s`. Référence numérique (RK4 à 40 000 pas) : `z = 17.611658 m`, `v_z = -8.724579 m/s`. Écart en `z` à `h = 0.01 s` : `-0.066198 m` ; rapports d'écarts dans `[1.95, 2.05]` pour `h = 0.02, 0.01, 0.005 s`.
- **Hors domaine** — `d = 0.1 m` à `40 m/s` (`Re > 2e5`) : le pas est refusé et l'état conservé.

Références calculées en Python le 27 novembre 2026, avant l'implémentation.

## Traînée d'une forme quelconque

Voir la [fiche](../knowledge/physics/mechanics/drag.md) ; `crates/physics-dynamics/tests/shape_drag.rs`.

| Cas | Référence | Tolérance |
| --- | --- | --- |
| Boule, air et eau | `SphereDrag` | Exact |
| Cube de face, `Re = 1,5×10⁵` | `C_D = 1,05` (Hoerner) | `30 %` : la corrélation donne `29 %` de moins |
| Plaque de travers et dans le fil | Traînée au moins 3 fois plus grande de travers | — |
| Très lent, très rapide | Force linéaire, puis quadratique | `1e-3` ; `1e-9` |
| Pavé lâché dans un vent de 2 m/s | Suit le vent ; traînée égale au poids | `1e-6` |
| `Re > 2×10⁵` | Pas refusé | — |

La tolérance du cube a été fixée en connaissant l'écart.

## Poussée d'Archimède

Voir la [fiche](../knowledge/physics/mechanics/buoyancy.md). `ρ_f = 1000 kg/m³`, `g = 9.81 m/s²`, départ au repos à l'origine.

- **Équilibre** — `m = 1 kg`, `V = 1 L`, 100 pas de 0.01 s : position et vitesse nulles à `1e-12` près.
- **Montée** — `m = 0.5 kg`, `V = 1 L`, `h = 0.01 s`, `T = 1 s` : `v_z = 9.81 m/s`, `z = 4.95405 m` (valeur d'Euler semi-implicite), à `1e-10` près.
- **Énergie potentielle** — `V = 1 L`, `z = 2 m` : `U = -19.62 J` à `1e-12` près.
- **Sédimentation** (`μ = 1e-3 Pa·s`, bille à 2650 kg/m³ avec `SphereDrag`) — vitesse limite à `1e-9` en relatif : `0.007956496 m/s` pour `d = 0.1 mm`, `0.734080119 m/s` pour `d = 1 cm`. Calcul Python indépendant du 27 novembre 2026.

## Flottaison

Voir la [fiche](../knowledge/physics/mechanics/buoyancy.md). Eau `ρ_f = 1000 kg/m³`, `g = 9.81 m/s²`, sphère `R = 0.05 m`, surface `z = 0`.

- **Volume immergé** — nul pour un centre à `z ≥ R`, moitié à `z = 0`, entier à `z ≤ -R` (`1e-12` en relatif) ; immergée, même force que `Buoyancy`.
- **Équilibre** — densité relative 0.5 : `z = 0` ; 0.25 : `z = 2R sin 10° = 0.017364817766693 m`. Reste en place à `1e-12 m` près sur 1000 pas de 1 ms.
- **Petite oscillation** — densité 0.5, `z₀ = 1e-4 m`, 80 000 pas par période `2π/√(3g/2R)` : `z/z₀ = 0, -1, 0, 1` aux quarts de période, à `1e-4` près.
- **Grande oscillation** — lâchée à `z = 0.08 m` (hors de l'eau), `h = 1e-4 s`, `20 000` pas : écart d'énergie inférieur à `1e-3` de l'énergie d'oscillation.

## Masse ajoutée

Bulle `d = 0.1 mm`, `ρ = 1.2 kg/m³`, dans l'eau (`μ = 1e-3 Pa·s`), avec gravité et poussée.

- **Départ** — premier pas de `1e-7 s` sans traînée : `a = 19.549537111 m/s²` à `1e-9` en relatif.
- **Vitesse limite** — avec `SphereDrag`, `h = 1e-5 s`, `1000` pas : `0.004972481712 m/s` à `1e-9` en relatif.

Références calculées en Python le 27 novembre 2026.

## Comparaison d'intégrateurs

Voir la [fiche](../knowledge/physics/numerical-methods/time-integration.md). Ordre des valeurs : Euler explicite, semi-implicite, Verlet.

- **Oscillateur, quart de période** — erreur `e` à `h = 0.01 s` : `0.050528077`, `0.031693788`, `0.000557224 m` (`1e-8`). Rapports quand `h` est divisé par deux : 2, 2 et 4, à 2.5 % près.
- **Oscillateur, 10 périodes** (`h = 0.01 s`) — énergie finale / initiale : `51.4221741`, `0.999350254`, `0.999999894`.
- **Chute libre** (`h = 0.01 s`, `T = 2 s`) — écart en `z` : `+0.0981`, `-0.0981`, `0 m` (`1e-10`).
- **Verlet avec traînée quadratique** (chute ci-dessus) — écarts à `h = 0.01 s` : `+1.3974e-5 m` et `+6.054e-5 m/s` ; rapports dans `[3.9, 4.1]`.
- **Validité** — avec Verlet, un état prédit hors domaine fait refuser le pas.

## Plusieurs corps

- **Indépendance** — trois corps (ressort, traînée quadratique, projectile) sous gravité commune, 200 pas, pour les trois intégrateurs : état **exactement** égal à celui du corps simulé seul.
- **Champ** — il agit aussi sur un corps ajouté après lui ; des masses différentes tombent de même.
- **Tout ou rien** — un corps hors domaine fait refuser le pas ; aucun corps ni le compteur ne changent.
- **Reproductibilité** — deux exécutions identiques de 500 pas donnent les mêmes valeurs, au bit près.
- **Énergie** — l'énergie totale est la somme sur les corps.
- **Export `drop-race`** — 603 lignes de données ; à `T = 2 s`, `z = 10.2819`, `16.8624838` et `17.5454596 m` à `1e-9` près.

## Contacts

Voir la [fiche](../knowledge/physics/mechanics/contacts.md).

- **Choc frontal** — `m₁ = 1 kg` à `2 m/s`, `m₂ = 3 kg` au repos : pour `e = 1, 0.5, 0`, `v₁ = -1, -0.25, 0.5` et `v₂ = 1, 0.75, 0.5 m/s` (`1e-12`).
- **Choc oblique élastique** — quantité de mouvement et énergie conservées à `1e-12`.
- **Masse ajoutée** — inertie 2 kg contre 1 kg, élastique : `v₁ = 2/3`, `v₂ = 8/3 m/s` (`1e-12`).
- **Rebond** — chute libre de 1 m, `e = 0.8`, `h = 1e-4 s` : hauteur `0.64 m` à `2e-3 m`. **Précision (Verlet)** : écart à la solution exacte sur 2 s au plus `6e-5 m` à `h = 2 ms`, `2e-5 m` à `1 ms`, ordre 2.
- **Repos** — `h = 1e-3 s` : écart à la position posée au plus `g h²`, vitesse au plus `g h`.
- **Grande vitesse** — 10 m par pas : instant exact, positions à `1e-9 m` ; 13 rebonds entre deux murs en un pas.
- **Gaz** — 27 sphères élastiques en boîte, 400 pas : ni sortie ni recouvrement (`1e-6 m`), énergie à `1e-9`.
- **Piles sans frottement** — 20 pavés, 8 sphères, 100 kg sur deux fois 1 kg, 1000 pas : positions et vitesses à `1e-4` (glissement lent attendu) ; quelques pas peuvent ne pas converger (au plus 5 %).
- **Piles avec frottement** (`μ = 0.5`) — 10 pavés, 500 pas : `1e-4 m`. Trois cubes lâchés : colonne à `1e-5 m`.
- **Formes** — six formes se posent sur un sol à `1e-4 m` ; les 36 paires se heurtent à 100 m/s sans se traverser, quantité de mouvement à `1e-9`, énergie à `1e-4`.
- **Géométrie** — écarts exacts à `1e-8 m` (pavés, sphère-pavé) ; pour toute paire convexe, séparation le long de la normale à `2e-3 m`.
- **Piles de cubes à `h = 1/120 s`** (V0.5) — cubes de 10 cm, `10 kg`, `μ = 0.5` entre eux et avec le sol : 5 cubes, 10 s ; 10 cubes, 5 s ; 20 cubes, 15 s ; 10 cubes décalés alternativement de 1 cm, 30 s. Écart maximal à la pose `1e-5 m`, vitesse au plus `1e-4 m/s`, aucun pas non convergé. Les cas longs : `cargo test --release -p physics-dynamics --test collisions tower -- --ignored`. **Limite mesurée** : 20 cubes décrochent vers 20-40 s ; 40 cubes tiennent 10 s (`~40 ms/pas`). Sans la résolution exacte (`refine`), 8 cubes était la limite.
- **Tas denses** — 40 corps : aucune création d'énergie, aucune fuite (`1e-4 m`).
- **Colonne élastique lâchée** — Verlet, 5 s, `h = 10, 5, 1 ms` : gain au plus `1 %` (observé : `0.36 %` au pic à `1 ms`) ; énergie finale au moins `90 %` (`10` et `5 ms`) et `96 %` (`1 ms`).
- **Bilan d'énergie** — un excès est retiré en conservant la quantité de mouvement ; un contact passif n'est pas modifié.

## Rotation

Voir la [fiche](../knowledge/physics/mechanics/rotation.md).

- **Toupie symétrique** (barreau 1×1×2) — précession `Ω = (I₃-I₁)/I₁ ω₃` : erreur au plus `5e-4` à `h = 10 ms`, ordre 2.
- **Corps libre à trois moments distincts** — se retourne (axe intermédiaire) ; énergie à `1e-4`, moment cinétique à `1e-10`.
- **Couple constant** — `ω = τ t / I` à `1e-10`.
- **Propriétés de masse** — polyèdre et assemblage égaux au pavé exact à `1e-12` ; tétraèdre : volume `1/6`.
- **Choc excentré élastique** — quantité de mouvement, moment cinétique total et énergie à `1e-9`.
- **Boîte qui culbute** — coins jamais sous `-2e-3 m`, énergie au plus `+0.1 %`, finit posée et immobile.

## Frottement

- **Plan incliné à 20°** — `v = g (sin θ - μ cos θ) t`, ou immobile si `μ ≥ tan θ` : `μ = 0.5, 0.2, 0` à `1e-3 m/s`, sans basculer.
- **Bille qui roule** — `a = 5/7 g sin θ`, `ω = v / r` (`1e-3`).
- **Bille glissante** — `v = v₀ - μ g t`, puis roulement à `5/7 v₀` (`1e-3`).
- **Associations refusées** — forme sans contact, restitution hors `[0, 1]`, surface libre avec immersion totale, forme absente ou inadaptée à une loi, plan mobile.

## Entrées invalides

Vérifier aux points d'entrée concernés qu'une masse nulle ou négative, un pas nul ou négatif et toute composante physique non finie sont refusés. Vérifier qu'un pas dont le résultat est non fini ne publie aucun nouvel état et conserve l'indice précédent.

Sources des valeurs théoriques dans les fiches [chute libre](../knowledge/physics/mechanics/free-fall.md) et [intégration temporelle](../knowledge/physics/numerical-methods/time-integration.md).

## Structures

Voir la [fiche](../knowledge/physics/mechanics/structures.md). Dans `crates/physics-structures`.

- **Statique** — colonne, poutre encastrée (`Σ m g x`), plateau sur deux appuis égaux, groupe libre en traction : `1e-6 N`.
- **Taux de travail** — traction et flexion calculées à la main (`1e-12`).
- **Porte-à-faux soudé** — plateau d'acier débordant d'un socle ancré : tient, taux égal à la statique à `5 %`.
- **Colle** — tient à faible débord ; cède à grand débord, et la pièce tombe.
- **Ancrage** — s'arrache sous un grand bras de levier.
- **Chute libre** — taux nul.
- **Mur au mortier** — cinq briques, 600 pas : aucune rupture, déplacement au plus `1e-3 m`.
- **Choc** — boulet à 25 m/s sur un mur ancré collé : rupture.
- **Appui au sol** — rangée de huit briques, une seule ancrée : tient.
- **Retrait** — la partie tenue se sépare et tombe.
- **Fixations** — liste selon les matériaux et le sol.

### Casse des pièces

- **Coupes** — les morceaux d'une poutre partagent son volume et gardent huit sommets.
- **Console sous son poids** — `V = m g x / L`, `M = V x / 2` à `1e-9`.
- **Poutre sur deux appuis** — contrainte à mi-portée à `15 %` de la statique.
- **Poutre chargée** — le granite et le sel gemme se fendent au milieu ; l'acier, le verre et le rubis tiennent.
- **Clivage** — angles entre plans à `1e-9°` ; barreau de diamant et de calcite tiré : contrainte normale `σ cos²θ` à `1e-9` relatif, cission moyenne `σ sinθ cosθ` à `1e-3 Pa` ; une dalle de fluorite frappée se fend de biais.
- **Verre trempé** — 32 éclats de verre ordinaire, volume total à `1e-9 m³`, centre de masse conservé à `1e-9 m`, fixations rompues.
- **Dalle à plat** — un poids ne la casse pas.
- **Chute** — rien en chute libre ; la dalle (calcaire, verre) se brise sur une cale.
- **Aucune fausse casse** — les quatre scènes et une colonne de huit blocs, plusieurs secondes.
- **Régression** — un objet simplement posé en déséquilibre ou contre une face tombe jusqu'en bas.

## Articulations

Voir la [fiche](../knowledge/physics/mechanics/joints.md). Dans `crates/physics-dynamics/tests/joints.rs`. Pendule pesant : boule de `2 kg` et `0.1 m` de rayon, centre à `1 m` du pivot, `I = I_boule + m L²`, `g = 9.81 m/s²`.

- **Période** (`h = 1 ms`) — `T = 4 K(sin(θ₀/2)) / k`, `K` par moyenne arithmético-géométrique : écart relatif au plus `1e-5` pour `θ₀ = 0.1, 1, 2 rad`.
- **Angle** (`θ₀ = 1 rad`, `T = 3 s`) comparé à `I θ'' = -m g L sin θ` intégré par Runge-Kutta d'ordre 4 à `0.1 ms` : erreur `-1.9e-3`, `-4.7e-4`, `-1.2e-4`, `-3.0e-5`, `-7.4e-6 rad` pour `h = 20, 10, 5, 2.5, 1.25 ms` ; ordre 2 (rapports entre `3.8` et `4.2` vérifiés à `h = 10, 5, 2.5 ms`, erreur finale au plus `5e-5 rad`).
- **Pivot et énergie** (`θ₀ = 1.5 rad`, `h = 1 ms`, 10 s) — distance au pivot à `1e-9 m`, énergie à `1e-5` en relatif.
- **Double pendule** (`h = 0.5 ms`, 5 s) — distances à `1e-9 m`, énergie à `2e-3` en relatif.
- **Corps libres liés** — quantité de mouvement à `1e-9`, moment cinétique à `1e-4`.
- **Pendule contre un obstacle fixe** (`e = 0` et `0.5`, 3 s) — écart du pivot `1e-6 m` au plus (mesuré `< 1e-13`), pénétration `1e-3 m` au plus (mesuré `< 1e-9`), aucun gain d'énergie.
- **Charnière** — pendule plan comme la référence (erreur d'angle `3e-3 rad` au plus à `h = 1 ms`), vitesse le long de l'axe supprimée (`1e-9 m`).
- **Butée** — le pendule ne dépasse pas `φ = 0.5` (à `1e-6`), l'atteint, écart du pivot `1e-9 m`, aucun gain d'énergie.
- **Moteur** — sans gravité, `ω = (τ / I) t` à `1e-3` relatif, puis vitesse visée tenue à `1e-6`.
- **Refus** — corps sans forme de contact, point non fini, deux fois le même corps ; une rotule disparaît avec son corps.
- **Avant correction** : sans le terme `déplacement / h` de SHAKE, le même schéma n'était que d'ordre 1 (`6.6e-2`, `3.3e-2`, `1.7e-2 rad`).

## Mur frappé

Voir la [fiche](../knowledge/physics/mechanics/structures.md). Dans `crates/physics-structures/tests/structures.rs`, démonstration de la V0.5 : mur libre de 20 briques (`0.4 × 0.2 × 0.2 m`, `608 kg`) liées au mortier, boulet d'acier de `16.7 kg` à `12 m/s` à mi-hauteur.

- **Avant le choc** — aucune rupture, un seul groupe de 20.
- **Après** — `17` joints de mortier rompus sur `27`, `10` restent ; groupes `[1, 1, 1, 1, 2, 2, 2, 2, 4, 4]` ; aucune brique fendue ; déplacement maximal `1.8 cm`.
- **Seuils vérifiés** — joints rompus au moins `10`, tous de mortier ; liaisons restantes au moins `5` ; au moins 5 groupes, le plus grand de 2 à 19 briques ; pas de fente ; déplacement au plus `10 cm`.

Un mur ancré cède aussi à ses joints, et l'élan du choc est transmis aux briques libérées (`J' = J/(1 + m/M)`).

## Référentiels

Voir la [fiche](../knowledge/physics/mechanics/reference-frames.md). Dans `crates/physics-dynamics/tests/reference_frames.rs`. Le calcul avec forces fictives est comparé au mouvement inertiel exact changé de repère, à `T = 2 s`.

- **Origine accélérée** — chute et lancer : `1e-10`.
- **Rotation uniforme, mise en rotation, bout d'un bras tournant** — `h = 5, 2.5, 1.25 ms` : erreurs de position et de vitesse divisées par 3,5 à 4,5 à chaque raffinement ; au pas le plus fin, position `1e-4 m` et vitesse `2e-4 m/s`. Le seuil de vitesse, d'abord fixé à `1e-4`, a été relevé après mesure (`1.4e-4` avec le bras de 4 m).
- **Rotation libre d'un pavé** vue d'un repère qui accélère en tournant — égale au calcul inertiel : orientation `1e-12`, vitesse angulaire `1e-9`.
- **Rebonds élastiques** sur un sol sans frottement, repère à `1.5 rad/s` — position à `2e-3 m` du calcul inertiel.
- **Plateau tournant** (`μ = 0.5`) — à `Ω² r < μ g`, déplacement au plus `1e-3 m` en 2 s ; au-delà, l'objet part vers l'extérieur.
- **Refus** — modèle à masse ajoutée dans un repère non inertiel ; repère non fini.

## Mise en sommeil

Voir la [fiche](../knowledge/physics/mechanics/sleeping.md). Dans `crates/physics-dynamics/tests/sleeping.rs`, chaque cas comparé au calcul sans sommeil, cubes de `10 kg`, `h = 1/120 s`.

- **Pile de trois** — endormie, immobile, à `2e-3 m` du calcul complet ; le sol reçoit toujours les trois poids à `2 %`.
- **Choc à `12 m/s`** — la pile se réveille avant ; quantité de mouvement horizontale à `5 %` de l'élan initial du calcul complet.
- **Appui retiré** — réveil et chute.
- **Impulsion** — réveil ; glissement `v² / (2 μ g)` à `3 cm`, puis nouveau sommeil.
- **Centre au ras d'une arête** — ne dort pas.
- **Sommeil partiel, pile de quatre sous un cube qui ne peut pas dormir** — les trois du bas dorment, le sommet reste éveillé ; positions à `2e-3 m` du calcul complet ; le sol reçoit les quatre poids à `2 %`. Sans sommeil partiel, rien ne dort.
- **Sommeil partiel, charge doublée** (cube posé sur le sommet) — réveil ; **sommet retiré** — réveil.
- **Sommeil partiel sur un appui qui ne peut pas dormir** — rien ne dort, à aucun pas.
- **Sommeil partiel sans corps agité** — mêmes bits que le sommeil ordinaire.

## Énergie d'une fissure

Voir la [fiche](../knowledge/physics/mechanics/structures.md). Dans `crates/physics-structures/src/fracture.rs` : section de `0,2 × 0,1 m`, longueur caractéristique `0,1 m` ; seuil `max(1, √(0,6 / L))` à `1e-9` pour des pièces de `2,4`, `0,6`, `0,3` et `0,15 m`.

## Groupes serrés

Dans `crates/engine-core/src/solver.rs` : piles indépendantes résolues sur les seuls contacts utiles ; sans frottement, approche en trop au plus `1e-3 m/s` ; avec frottement, pas moins bien que 4000 passages complets ; cône de frottement respecté ; résultat reproductible.

## Solides déformables (M1, statique)

Voir la [fiche](../knowledge/physics/mechanics/deformable-solids.md). Dans `crates/physics-deformable/tests/elasticity.rs`. Tétraèdres linéaires (découpage de Kuhn, six par cube), élasticité corotationnelle, équilibre par Newton et gradient conjugué.

- **Mouvement rigide** — bloc tourné de 2,1 rad et translaté : énergie `≤ 1e-9 J`, force parasite `≤ 1e-12 E L²`.
- **Invariance par rotation** — énergie identique à `1e-11` en relatif, forces tournées avec le solide à `1e-10`.
- **Conservation** — somme des forces et des moments nulle à `1e-12` de la plus grande force.
- **Forces = −∇énergie** — différences centrées (`1e-6 m`), écart `≤ 1e-7` de la plus grande force.
- **Barre en traction** (`E = 210 GPa`, déformation `5e-6`, puis `E = 1 MPa`, déformation `10 %`) — `u_x = σ L / E` et contraction latérale `−ν σ / E` : écart `≤ 1e-8` de l'allongement. Le champ linéaire est exact pour ces éléments et ce modèle quand les axes principaux sont ceux de la barre.
- **Poutre en porte-à-faux**, `L = 1 m`, section `0,1 × 0,1 m`, `E = 1 GPa`, `ν = 0,3`, charge `100 N` en bout (flèche d'Euler-Bernoulli `4,000 mm`, avec cisaillement de Timoshenko `κ = 5/6` : `4,031 mm`). Flèche mesurée sur la flèche de Timoshenko, par éléments dans l'épaisseur : `1 → 0,219`, `2 → 0,504`, `3 → 0,684`, `4 → 0,787`, `6 → 0,887`, `8 → 0,930`, `12 → 0,963`. **Verrouillage** : les tétraèdres linéaires raidissent la flexion, la flèche approche la théorie par le bas ; ordre de convergence mesuré environ `1,6` (test `≥ 1,4`, long). Ne pas valider de flexion avec moins de 8 éléments dans l'épaisseur à mieux que 10 %.
- Refus : positions de mauvaise longueur, blocages inconnus, rigidité singulière (sans appuis), élément retourné.

### Flexion, tétraèdres quadratiques

Dans `crates/physics-deformable/tests/quadratic.rs`. Poutre d'acier encastrée `2 m × 3 cm × 3 cm`, `10 N` répartis sur le bout libre, flèche de Timoshenko `P L³/(3 E I) + P L/(κ G A)` (`1,882 mm`). Statique (`h → ∞`).

- **20 × 2 × 2 divisions** : quadratiques à `3 %` (mesuré `0,991`) ; linéaires `< 0,35` (mesuré `0,070`, verrouillage).
- **10 × 1 × 1 divisions** : quadratiques à `6 %` (mesuré `0,977`).
- **Forces = −∇énergie** (différences centrées), **mouvement rigide** sans énergie (`≤ 1e-9 J`) ni force, **corps libre** (trapèzes) : quantité de mouvement conservée, moment cinétique à `1e-5` (dérive du schéma : `2,3e-6`, contre `5,1e-6` en linéaire), énergie à `1e-3`.
- **Bloc posé au sol** : ne traverse pas (`≥ −1e-6 m`), vitesse finale `≤ 1e-3 m/s`.
- Refus : `mechanical_heat` sur des éléments quadratiques.

### Dynamique (M1, étape 2)

Dans `crates/physics-deformable/tests/dynamics.rs`. Deux schémas implicites, Newton à rigidité gelée et gradient conjugué : Euler implicite (ordre 1, dissipatif) et règle des trapèzes (Newmark `β = 1/4`, `γ = 1/2`).

- **Corps libre en rotation** (cube de `0,2 m`, 500 pas de `1 ms`, trapèzes) — quantité de mouvement conservée à `1e-9`, centre de masse en ligne droite à `1e-9 m`, moment cinétique à `1e-6`, énergie totale à `1e-6`.
- **Vibration libre d'une poutre** (porte-à-faux `L = 1 m`, section `0,1 m`, `E = 1 GPa`, `ρ = 1000 kg/m³`, lâchée de sa flèche statique) — trapèzes : énergie totale conservée à `1e-6` (mesuré `1.6e-8` à `2e-4 s`) ; Euler implicite : dissipation `> 1e-3`.
- **Fréquence propre** (`ω₁ = (1,875)² √(E I / ρ A L⁴) = 101,5 rad/s`, `T = 61,9 ms`) — période mesurée sur la période théorique : `0,571` (1 élément dans l'épaisseur), `0,817` (2), `0,893` (4). Plus courte que la théorie : même verrouillage que la statique. Le pas de temps change la période de moins de `3 %` (`8e-4` à `2e-4 s` : `0,808` à `0,821` à 2 éléments).
- **Ordre en temps des trapèzes (mesuré le 6 décembre 2026, approché)** : voir le test `the_trapezoidal_period_error_decreases_at_about_second_order` — périodes `0,6015`, `0,5783`, `0,5714` aux pas `4`, `2`, `1 ms`, écarts successifs dans le rapport `3,4` (ordre 2 : `4`) ; sous `1 ms` le bruit de mesure (`~1e-3`) domine. Ancienne mesure à l'instant fixe : La flèche à un instant fixe, comparée à une référence à `2,5e-5 s`, n'est pas monotone en `h` (`1,1e-5`, `5,4e-6`, `2,3e-6`, `1,3e-8`, `3,6e-7` pour `h = 1,6e-3` à `1e-4`) : les modes de haute fréquence non résolus (`ω h ≫ 1`) gardent un déphasage. Euler implicite montre l'ordre 1 à petit pas (erreur divisée par `≈ 2`). Mesure propre à faire avec une condition initiale pure en mode 1.

### Chaleur (M1, étape 3)

Dans `crates/physics-deformable/tests/thermal.rs`. Acier : `E = 210 GPa`, `ν = 0,3`, `ρ = 7800 kg/m³`, `k = 50 W/m/K`, `c = 500 J/kg/K`, `α = 1,2e-5 /K` ; barre `1 × 0,1 × 0,1 m`, bords latéraux isolés.

- **Conservation** — solide isolé : énergie thermique `Σ C_i (T_i − T_ref)` conservée à `1e-10` en relatif ; champ uniforme inchangé ; une source de `100 W` pendant `10 s` ajoute `1000 J` à `1e-9` près.
- **Régime permanent** entre deux parois à `300 K` et `400 K` — profil linéaire à `1e-8 K`.
- **Décroissance d'un sinus** `T = T_ref + 10 sin(π x / L) exp(−t / τ)`, `τ = L² / (a π²)`, `a = k / ρ c`, ses extrémités à `T_ref`, à `t = τ / 2` — erreur espace : `2,5e-2 K` (10 éléments), `6,4e-3 K` (20) : **ordre 1,97** (test `≥ 1,8`) ; Euler implicite d'ordre 1 en temps (la part d'erreur due au pas est divisée par `≈ 2` quand le pas est divisé par 2).
- **Dilatation libre** — barre chauffée de `100 K` : `x = (1 + α ΔT) X` à `1e-12 m`, énergie élastique nulle.
- **Dilatation contrariée** — barre tenue aux deux bouts, chauffée de `10 K` : force sur l'appui `E α ΔT A` à `1,2e-4` en relatif (test `≤ 5e-4`).
- Refus : matériau sans propriétés thermiques, pas nul, tailles incohérentes, sommet inconnu, température négative, dilatation donnant un facteur `≤ 0`.
- **Effet Kelvin** — traction uniaxiale adiabatique : chaleur `−α T σ V` à `2e-3` près ; compression uniforme : `T (3Kα) |tr ε| V` ; un aller-retour rend sa chaleur (`1e-9`).
- **Dissipation** — barre isolée amortie, sans dilatation : énergie mécanique et thermique conservée à `1e-6` près de l'énergie dissipée (mesuré : `2e-10`).

### Contacts avec obstacles fixes (M1, étape 4)

Dans `crates/physics-deformable/tests/contact.rs`. Obstacles à distance signée (plan, boule, boîte), contact sommet par sommet, inélastique.

- **Bloc lâché** (`E = 1 MPa`) — aucun sommet sous le sol, énergie totale (élastique + cinétique + potentielle) sans gain.
- **Sol sans frottement** — quantité de mouvement horizontale conservée.
- **Colonne debout** (`E = 100 MPa`, `L = 1 m`, 6 et 12 divisions, 1 s, pas `5 ms`) — contraction `ρ g L² / (2 E) = 4,905e-5 m` à `0,03 %` (à `E = 1 MPa` le poids propre dépasse la charge d'Euler : la colonne flambe).
- **Frottement** (`E = 1 GPa`, `v₀ = 1 m/s`, `μ = 0,3`, 0,2 s) — vitesse `1 − μ g t` à 5 %.
- **Boule et boîte** fixes recouvrant le bloc : tout sommet ramené dehors (`≥ −1e-14`) ; refus d'un frottement négatif ou d'une restitution `> 1`.

### Corps rigides mobiles (M1, étape 5)

Dans `crates/physics-deformable/tests/rigid.rs`.

- **Boîte au repos sur une colonne** (colonne `0,2 × 0,2 × 1 m`, `E = 1 GPa`, base encastrée, boîte de `2000 kg`, 1 s, pas `5 ms`) — compression `(M g + m g/2) L/(E A) = 4,95e-4 m` à 5 % (mesuré `4,85e-4`, base encastrée un peu plus raide), vitesse verticale `< 1e-6`, sommet touchant la boîte à `5e-5 m`. Le test sans encastrement (sol sans frottement) bascule : équilibre instable physique, pas un défaut.
- **Boule sur un bloc libre** (`5 kg`, `2 m/s`, hors centre) — quantité de mouvement totale conservée à `1e-6`, moment cinétique à `1e-4`, énergie totale sans gain, boule freinée.
- Refus : masse nulle, rayon négatif, centre non fini.

### Couplage avec une simulation (M1, étape 6)

Dans `crates/physics-coupling/tests/coupling.rs`. Les corps appartiennent à une `Simulation` (`Integrator::SemiImplicitEuler`), le solide est avancé par `Coupling::advance`.

- **Boîte de la simulation sur une colonne** (mêmes données que le cas précédent, 200 pas de `5 ms`) — compression à 5 % de `(M g + m g/2) L/(E A)`, vitesse verticale `< 1e-4 m/s`. Avec Verlet vitesse (défaut) : `3,6e-4 m` au lieu de `4,95e-4 m` (corps soulevé de `½ g h²` par pas) ; d'où l'Euler semi-implicite exigé.
- **Boule de la simulation sur un bloc libre** (`5 kg`, `2 m/s`, sans gravité) — quantité de mouvement totale (simulation + solide) conservée à `1e-6`, boule freinée.
- **Cylindre** de la simulation sur la colonne : même compression à 5 %. **Simulation avec sommeil** : même résultat. **Deux boîtes empilées** (le corps du bas inscrit avec la charge `(M₁ + M₂) g`) : compression `(M₁ + M₂) g L/(E A)` à 5 %, écart des deux boîtes `0,2 m` à `1e-3`. Avec la charge du seul corps du bas : compression doublée (`9,8e-4 m`), retard d'un pas sur le poids porté.
- **Intégrateur** : `advance` refuse Verlet vitesse (`CouplingError::Integrator`).

## Ondes

Voir la [fiche](../knowledge/physics/waves/linear-waves.md). Dans `crates/physics-waves/tests/waves.rs`. Tolérances fixées avant la première exécution.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Corde attachée, `c = 2 m/s`, 40 puis 80 mailles, `t = 0,3 s`, sans et avec `γ = 3 /s` | Mode 1 analytique | Ordre entre 1,9 et 2,1 ; erreur `< 1e-3` à 80 mailles | Ordre 2,000 ; `8,6e-5` et `4,6e-5` |
| Mode (1, 2, 1) d'une boîte de 1 m, air, 16 mailles, 200 pas | Relation de dispersion numérique | `1e-10` | `4,6e-15` |
| Impulsion lâchée au repos, 1D, pas limite | d'Alembert | `1e-11` | `4,1e-15` |
| Boîte moitié air, moitié eau, 500 pas | Invariant constant | `1e-11` relatif | `2,0e-15` |
| Même boîte, amortie ou à bords absorbants | Invariant jamais croissant | `1e-12` relatif par pas | Respecté |
| Passage de `ρ c = 1` à `ρ c = 3` | `R = 1/2`, `T = 3/2` | `0,01` et `0,03` en absolu | `0,5000`, `1,5000` |
| Sortie en incidence normale (onde de 0,5) | Écho nul | `< 1e-3` à 400 mailles, divisé par plus de 3,5 quand `dx` est divisé par 2 | `9,3e-4` puis `2,3e-4` |
| Bout libre et bout attaché, aller-retour | Amplitude `+1` et `−1` | `1e-3` | Respecté |
| Source ponctuelle 3D, à `0,5` et `0,69 m` | `S(t − r/c) / (4 π b r)` | 3 % du pic | 0,45 % et 0,89 % |
| 1, 2 et 8 fils | Mêmes bits | Exact | Respecté |

Refusés : milieu ou grille invalides, pas au-delà de la limite de stabilité, état initial non fini, source hors de la grille, sur un nœud tenu ou non finie (état inchangé).

## Lumière

Voir la [fiche](../knowledge/physics/waves/geometrical-optics.md). Dans `crates/physics-optics` (`tests/light.rs` et tests des modules). Les parts de puissance `p` sont mesurées sur 200 000 paquets, à graine fixe, et comparées à 5 écarts types `√(p (1 − p) / N)`.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Verre `n = 1,5`, incidence normale et angle de Brewster | `R = 4 %` ; `Rp = 0` | `1e-14` | Respecté |
| Réflexion totale, à `1e-3 rad` de l'angle limite | Totale au-delà seulement | Exact | Respecté |
| Prisme équilatéral N-BK7, 450, 550 et 650 nm | `D = 2 asin(n/2) − 60°` | `1e-9 rad` | Respecté, bleu le plus dévié |
| Goutte d'eau, une réflexion interne, 550 nm | Déviation minimale analytique | `1e-6 rad` | `41,83°` |
| Lentille boule, rayon à `1e-3 R` de l'axe | `f = n R / (2 (n − 1))` | `1e-5 R` | Respecté |
| Lame de verre, `α d = 0` et `0,6` | Somme des échos internes | 5 σ | `0,9227` pour `0,9231` transmis (`α = 0`) |
| Source ponctuelle et boule, à 2 et 4 rayons | Angle solide | 5 σ | `0,0680` pour `0,0670` ; `0,0163` pour `0,0159` |
| Boule chaude au-dessus d'un plan noir | Moitié de `ε σ T⁴ S` | 5 σ | `0,49998` |
| Plan mat, part réfléchie `0,3` | `0,3` ; `⟨cos θ⟩ = 2/3` | 5 σ | `0,2984` |
| Argent, incidence normale | `1 − R = 4 n / ((n + 1)² + k²)` | 5 σ | `0,0168` pour `0,0172` |
| Ombre de chaque forme du moteur | Section géométrique | 5 σ | Respecté |
| Verre en deux morceaux collés, superposés ou assemblés | Bloc unique | 5 √2 σ | Respecté |
| Tout à `1500 K`, ciel compris | Luminance `B(λ, T)` partout | `1e-12` | Respecté |
| Lampe sphérique vue sur un sol mat | `ρ B (R/d)²` | 5 σ | `0,1249` pour `0,1250` |
| Sol mat sous un soleil de demi-angle `a = 4,65e-3` et `0,3 rad` | `ρ L sin² a cos θ` | `2e-3` relatif | `5e-6` et `3,3e-4` |
| Soleil visé, sol, verre et boule mate, quatre points | Même disque trouvé au hasard | 5 σ (ou `5e-3` relatif) | Respecté, 1,9 σ au plus |
| Pavé en triangles, convexe et non convexe | Forme du moteur ; faces à `1e-12 m` | 5 σ | `0,3792` pour `0,3792` |
| Spectre du corps noir à `5772 K`, sous 0,4, 0,7 et 2 µm | Intégrale de Planck | 5 σ | `0,1219`, `0,4882`, `0,9392` |
| Or, argent, cuivre, aluminium, fer de face, à 610, 550 et 450 nm | Seconde mesure publiée (base refractiveindex.info) | `0,1` | Respecté |
| Indice à 589 nm de neuf verres et cristaux | Tables de pierres ; valeurs usuelles pour les verres, la silice, le sel et le diamant | `2e-3` (corindon `8e-3`, verres `1e-2`) | Respecté |
| Métal satiné et brossé : lois de tirage, réciprocité, limite du poli | Théorie des facettes | Voir `facets.rs` | Respecté |
| Soleil visé et trouvé au hasard, cuivre satiné et brossé | Même luminance | 5 σ | Respecté |
| Photo sur carte graphique (`f32`), trois scènes, 160 × 90 : matières, formes, maillage creux et verres | Processeur (`f64`) | Image `1 %` ; carreau de 10 × 10 pixels `3 %` + 5 σ | Image `2,5e-4` au plus ; tous les carreaux respectés |
| Lumière en direct, 960 × 540, douze formes mates : caméra puis corps en mouvement, puis 400 images à l'arrêt | Photo, 1500 passes | Écart quadratique : un tiers d'une passe brute du processeur (`36` niveaux sur 255) ; `2` à l'arrêt | `1,4` ; `1,6` ; `0,5` |
| Même suite, métaux et verres | Photo, 1500 passes | Un tiers de `42` ; `6` à l'arrêt (`2` fixé d'abord, non tenu : taches de lumière des verres) | `7,7` ; `6,3` ; `4,5` |
| Bilan de puissance de chaque éclairement | Puissance émise | `1e-12` relatif | Respecté |
| 1, 2 et 8 fils | Mêmes valeurs | Exact | Respecté |

Refusés : maillage sans volume ou tourné vers l'intérieur, indice nul, absorption négative, part réfléchie hors de `[0, 1]`, pose non finie, forme plate, source sans puissance ou sans direction, aucun paquet.

## Son des chocs

[Fiche](../knowledge/physics/waves/impact-sound.md) ; `crates/physics-acoustics/tests/`.

| Cas | Référence | Tolérance | Résultat |
| --- | --- | --- | --- |
| Boule libre : torsion d'ordre 2 (cinq fois) et respiration | Lamb (1882), équations résolues dans le test | `2e-3` | Respecté |
| Barre élancée : première flexion, deux plans | Euler-Bernoulli | `5e-3` | Respecté |
| Degré croissant ; taille doublée | Fréquences qui baissent ; moitié | `1e-9` | Respecté |
| Barre frappée au nœud de la première flexion | Mode muet | `1e-2` | Respecté |
| Efficacités de rayonnement, ordres 0 et 1 | Formules exactes de la sphère | `1e-9` | Respecté |
| Choc de deux boules d'acier | Formule de Hertz | `1e-12` | `61 µs` |
| Boule rigide poussée | Impulsion d'un dipôle (Kirchhoff) | `0,05` | Respecté |
| Poussée longue | Somme de 400 poussées brèves | `1e-2` du maximum | Respecté |
| Pavé sans perte interne | Énergie émise = énergie reçue | `0,1` | Respecté |
| Massif infini, `ν` de 0 à 0,5 | Intégrale de Lamb, refaite par le test ; `67 %` en onde de surface à `ν = 0,25` | `2e-4` ; `1e-2` | Respecté |
| Barre posée : contact souple ; au nœud de la flexion | Perte comme la charge^(2/3) ; nulle | `1e-2` ; `1e-3` | Respecté |
| Contact qui dissipe | `η k φ² / 2ω` | `2e-2` | Respecté |
| Force en demi-sinusoïde, valeur par valeur | Son du choc de même forme | `2e-2` du maximum | Respecté |
| Sol et mur, source à 2 m | Trois sources images | `1e-9 m`, `1e-12` | Respecté |
| Mur de 16 blocs | Mur d'un seul bloc | `1e-9` | Respecté |
| Deux murs parallèles, 6 rebonds | Deux suites par nombre de rebonds | Exact | Respecté |
| Bord d'un grand mur, à 20 m (60 à 4000 Hz) et 4 m (dès 500 Hz) | Intégrale de Fresnel | `1 dB` | `0,8 dB` au pire |
| Paroi sans bord | Loi de masse | `1e-2` | Respecté |
| Petite plaque dans les graves ; boîte fermée | Rien de caché ; aucun contournement | `2e-2` ; exact | Respecté |
| Mur de 200 blocs, contourné | Mur d'un seul bloc | `3e-2` | Respecté |
| Dalle lancée à 2 m/s, `μ = 0,5` (bac à sable) | `v − μ g t` et poids | `0,15 m/s` ; `10 %` | Respecté |

Refusés : matière impossible, surface ouverte ou retournée, choc non fini ou sans durée. Pas de comparaison à un enregistrement.

## Fluides

[Fiche](../knowledge/physics/fluid-dynamics/incompressible-flow.md) ; `crates/physics-fluids/tests/flow.rs`. Tolérances fixées avant la première exécution. Longueur 1 m, sauf mention.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Tourbillons de Taylor-Green emportés par un courant, dans les trois plans, 32 puis 64 mailles, `ν = 0,01`, `t = 0,5 s` | Solution exacte, vitesse et pression | Ordre entre 1,8 et 2,2 ; vitesse à `0,02 m/s` | Ordres 1,999 et 1,995 ; `1,9e-3 m/s` |
| Écoulement de Beltrami emporté, 3D, 16 puis 32 mailles, `t = 0,25 s` | Solution exacte, vitesse et pression | Ordre entre 1,8 et 2,2 | 1,992 et 1,983 |
| Pas divisé par 2 deux fois, maillage fixe, avec parois | Ordre 3 en temps | Entre 2,8 et 3,2 | 3,010 |
| Fluide sans viscosité, périodique ou fermé, `0,4 s` | Énergie cinétique constante | `1e-3`, divisé par plus de 7 quand le pas est divisé par 2 | `5,5e-5` puis `6,9e-6` ; `1,3e-5` puis `1,7e-6` |
| Boîte périodique | Quantité de mouvement constante | `1e-10` (somme des vitesses) | Respecté |
| Eau au repos, `H = 1 m`, 10 s | `p = ρ g (H/2 − z)`, vitesse nulle | `1e-8 Pa`, `1e-12 m/s` | Respecté |
| Conduite plane, paroi mobile et poussée `G`, quatre orientations, 12 mailles | Couette et Poiseuille, plus `G h² / (8 ν)` | `1e-10 m/s` | Respecté |
| Cisaillement `sin(π y)` entre parois | Facteur discret ; `exp(−ν π² t)` | `1e-12` ; `2e-3` | Respecté |
| Bernoulli : tourbillons permanents sans viscosité, 64 mailles | `p + ½ ρ u²` constant sur chaque ligne de courant | `0,5 %` de `½ ρ U²`, ordre 2 | Respecté |
| Cavité entraînée, `Re = 100`, 64 mailles | Ghia et al. 1982, tableau I | `0,01` de la vitesse du couvercle | `0,0038` |
| Cavité, `Re = 1000`, 32 puis 64 mailles | Idem | `0,03`, et moins de la moitié de l'écart à 32 | `0,067` puis `0,017` |
| Cavité, `Re = 1000`, 128 mailles (test ignoré, 1 min en release) | Idem | `0,015` | `0,0030` |
| 1, 2 et 8 fils | Mêmes bits | Exact | Respecté |

Le pas de temps du cas de cisaillement a été réduit après la première exécution : il dépassait la limite de stabilité et le moteur le refusait. Aucune tolérance n'a changé.

Refusés : grille vide ou trop grande, paroi qui traverse le fluide, masse volumique ou viscosité invalides, état non fini, pas nul ou instable (état inchangé).

### Air et chaleur

[Fiche](../knowledge/physics/fluid-dynamics/natural-convection.md) ; `crates/physics-fluids/tests/heat.rs`.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Air au repos entre une paroi à 310 K et une qui reçoit 2 W/m², trois axes | Profil linéaire de Fourier | `1e-9 K` | Respecté |
| Onde de température emportée et étalée, 3D, 16 puis 32 mailles | Solution exacte | Ordre au moins 1,8 ; 1,6 si borné | 1,99 ; 2,94 |
| Créneau de 10 K dans un écoulement quelconque, transport borné | Aucune valeur hors du créneau ; moyenne constante | `1e-10 K` | Respecté ; le transport centré déborde de plus de 0,5 K |
| Onde interne, air chaud au-dessus, trois orientations, 32 mailles | `ω = √(g β ∂T/∂z) k / √(k² + m²)` | `0,2 %`, ordre 2 | `0,15 %` |
| Air sans viscosité ni conduction, boîte fermée, `0,4 s` | Énergie cinétique plus potentielle constante | `2 %` de l'énergie échangée, divisé par plus de 7 quand le pas est divisé par 2 | `4,7e-4` puis `5,9e-5` |
| Parois et source chauffantes, toutes options | Chaleur reçue = chaleur stockée | `1e-9` | Respecté |
| Seuil de convection entre deux plaques, 12 puis 24 mailles | `Ra = 1707,76` (nombre d'onde 3,117) | `1 %`, ordre 2 | `1649,7` puis `1692,8` (`0,9 %`) |
| Cavité chauffée d'un côté, `Ra = 10³`, 32 mailles | de Vahl Davis 1983 : `u_max` 3,649, `w_max` 3,697, `Nu` 1,118 | `1 %` | 3,663 ; 3,711 ; 1,120 |
| `Ra = 10⁴`, 48 mailles | 16,178 ; 19,617 ; 2,243 | `1 %` | 16,184 ; 19,656 ; 2,255 |
| `Ra = 10⁵`, 48 mailles | 34,73 ; 68,59 ; 4,519 | `2 %` | 34,87 ; 68,68 ; 4,592 |
| `Ra = 10⁶`, 96 mailles (test ignoré, 35 s en release) | 64,63 ; 219,36 ; 8,800 | `2 %` | 65,14 ; 221,63 ; 8,935 |
| Terme de sous-maille d'un cisaillement `sin(k y)`, 64 mailles | `−2 (C h)² k³ \|cos\| sin` | `1 %` | `0,55 %` |
| Sous-maille seule | Énergie décroissante, quantité de mouvement constante | Exact ; `1e-9` | Respecté |
| 1, 2 et 8 fils | Mêmes bits | Exact | Respecté |

Trois réglages revus après la première exécution, sans élargir de tolérance physique : `Ra = 10⁴` passé de 32 à 48 mailles (le Nusselt était à `1,1 %`), seuil de convection passé de 8 et 16 à 12 et 24 mailles, énergie rapportée à l'échange au lieu d'une valeur absolue. La scène `air` n'est comparée à aucune mesure.

### États de la matière

[Fiche](../knowledge/physics/thermodynamics/states-of-matter.md) ; `crates/physics-thermal/tests/states.rs`. Tolérances des chaleurs et des métaux fixées après les premières mesures.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Pression de vapeur de l'eau | Valeurs de contrôle IAPWS | `10⁻⁶` relatif | Respecté |
| Fusion des cinq glaces | Valeurs de contrôle IAPWS | `10⁻³ K` | Respecté |
| Eau liquide, 300 et 500 K sous 3 MPa | IAPWS : `115,3` et `975,5 kJ/kg` | `3 %` | `2,3` et `2,4 %` |
| Vapeur d'eau, 300 et 700 K sous 3,5 kPa | IAPWS | `0,1 %` | `10⁻⁴` |
| Chaleur d'ébullition du CO₂ | Span et Wagner, tableau 34 | `0,2 %` | Respecté |
| Pression de vapeur du fer, de l'aluminium et du cuivre | JANAF, 2000 et 2500 K ; 1000 K | `0,02` décade ; `0,12` | Respecté ; `0,114` au pire (fer) |
| Pente des courbes et chaleurs | Clausius-Clapeyron, vapeur parfaite | `7 %` au pire | Eau `0,5 %` ; CO₂ à 190 K `5,6 %` |

### Fusion et solidification

[Fiche](../knowledge/physics/thermodynamics/melting-liquid.md) ; `crates/physics-fluids/tests/melt.rs`. Tolérances fixées après les premières mesures.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Glace qui s'épaissit contre une paroi froide | Solution de Neumann (de mémoire) | `1 %` à 100 mailles | `0,6`, `0,5`, `0,3 %` à 25, 50, 100 |
| Croûte du lac d'Alae, vitesse de croissance | Peck : `0,00132 m/√s` | `15 %` | `0,00138` (`4,4 %`) |
| Chaleur d'une éclaboussure isolée | Conservée | `10⁻⁷` relatif | `4·10⁻¹³` |
| Boule qui rayonne | Température uniforme, équation intégrée | `3 %` de la baisse | `1,5 %` |
| Lave figée, colonne de 0,4 m, 1 s | Ne s'étale pas | `5 mm` | Moins de `0,1 mm` ; fondue : `1,58 m` |
| Corps froid dans un liquide chaud | Même température finale, bilan | `10⁻⁹` relatif | Respecté |
| 1 et 3 fils | Mêmes bits | Exact | Respecté |
| Scène `lave`, 18 s | Jamais plus chaude qu'au départ | `3 K`, au lieu de `0,05 K` avant le bilan exact des corps | `1,5 K` |

**La croûte d'Alae est trop épaisse en valeur absolue** : `1,22`, `2,15`, `3,07` et `3,78 m` à 10, 30, 60 et 90 jours, pour `1,05`, `1,95`, `2,83` et `3,50 m` mesurés (`8 à 17 %` de trop). Le test ne compare que la croissance entre ces dates. L'écart date surtout des premiers jours ; Peck attribue un retard semblable à une surface restée plus chaude au début, que le modèle n'a pas.

### Fonte des pièces

[Fiche](../knowledge/physics/thermodynamics/melting-liquid.md) ; `crates/physics-fluids/tests/thaw.rs`, `crates/physics-coupling/tests/floating.rs`, `crates/physics-structures/tests/structures.rs`. Tolérances fixées après les premières mesures.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Glace fondue dans l'eau, masse | Tout passe au liquide | `10⁻⁶` relatif | Respecté |
| Même cas, température finale, 12 et 18 mailles | Bilan de chaleur | `0,02 K` | Moins de `0,001 K` |
| Boule de glace tenue, 24 et 40 mailles | Rayon perdu, conduction presque stationnaire | `15 %` | `−7,8` et `−6,5 %` |
| Bloc d'aluminium de 13,8 kg chauffé à puissance fixe | `t = Q/P` : 20 s ; masse | `5 %` ; `10⁻³` | `20,1 s` ; respecté |
| Boule de glace d'une simulation, réduite au fur et à mesure | Masse totale | `10⁻⁴` | `10⁻¹⁴` |
| Pièce réduite de moitié | Masse et volume ; place et vitesse gardées | `10⁻¹²` ; exact | Respecté |
| Scène `fonte` | Masse perdue par les pièces = gagnée par le bain | `3 %` des pièces | `183,3 kg` des deux côtés |

La boule fond moins vite que la théorie, et l'écart diminue peu en raffinant : la solution comparée est elle-même approchée.

### Ébullition d'un bassin

[Fiche](../knowledge/physics/thermodynamics/boiling-liquid.md) ; `crates/physics-fluids/tests/boil.rs`. Tolérances fixées ou ajustées après les premières mesures.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Colonne à 100 °C, fond à 50 kW/m² | Débit de vapeur `Q/L` | `1 %` | `0,1 %` |
| Même colonne, part de vapeur | `α = j/(j + V)` | `2 %` | `0,1454` pour `0,1453` |
| Masse et chaleur, liquide seul | Conservées, vapeur sortie comprise | `10⁻⁹` ; `10⁻⁶` | Respecté |
| Bassin à 2 K de l'ébullition | Presque pas de vapeur à la moitié du temps `m c ΔT/P` (35 s) ; ensuite, chaleur en trop | `10⁻³` ; de `0,7` à `1,05` | `0,84` |
| Fond bouillant, eau froide au-dessus | Rien ne sort | Exact | Respecté |
| Eau de 0 à 9 m de profondeur | Température d'ébullition IAPWS | `0,25 K` | `0,18 K` au pire |
| Boule chaude tenue dans l'eau à 100 °C | Vapeur sortie, en part de la chaleur rendue ; masse | De `0,8` à `1` ; `10⁻⁵` | `0,93` ; `3·10⁻⁶` |

Aucune comparaison à un bassin bouillant mesuré : ces cas vérifient le calcul, pas le modèle.

### Trempe

[Fiche](../knowledge/physics/thermodynamics/quenching.md) ; `crates/physics-fluids/tests/quench.rs`. Tolérances écrites avant la première mesure, sauf la durée après la fin du film (d'abord `3 s`, puis `10 s`, jugées trop courtes).

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Film sur des boules de 6,35 et 9,53 mm, de 278 à 790 °C | Flux de Liu et Theofanous, avec et sans rayonnement | `20 %` | De `−14 %` à `+13 %` |
| Bille de nickel de 1 cm, de 830 à 250 °C, eau à 98 °C | Loi ajustée de Brissot et al. : `46,9 s` | `20 %` | `41,5 s` |
| La même jusqu'à 285 °C, eau à 95 °C | Même source : `40,5 s` | `20 %` | `35,5 s` |
| Après la fin du film | Moins de `15 s` jusqu'à 110 °C ; la mesure est bien plus brève | — | `10,5 s` et `12,5 s` |
| Courbe | Flux critique jamais dépassé, aucun saut | — | `1,10 MW/m²` |
| Boule d'acier de 6 cm à 800 °C | Chaleur rendue = chaleur reçue ; vapeur, en part de cette chaleur | `2 %` ; de `0,7` à `1,05` | `4·10⁻¹³` ; `0,93` |

La fin du film est elle-même ajustée sur Brissot et al. : seule la durée est une vraie comparaison.

### Grands écarts et corps dans l'air

[Fiche](../knowledge/physics/fluid-dynamics/air-and-bodies.md) ; `crates/physics-fluids/tests/air.rs`, et `crates/physics-coupling/tests/floating.rs` pour le couplage. **Tolérances fixées après les premières mesures** : elles gardent le résultat obtenu, elles ne prouvent pas une précision annoncée d'avance. « Long » : test ignoré, à lancer en release.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Boîte fermée de gaz, chauffée de plus de 80 K | Masse constante ; `ΔP V / (γ − 1)` = chaleur donnée | `1e-7` au premier pas, puis `1e-11` ; `1e-9` | Respecté |
| Même boîte avec une boule qui chauffe | Chaleur donnée = gaz + boule | `1e-3` | Respecté |
| Cavité de 240 à 960 K, `Ra = 10⁶`, propriétés constantes, 48 mailles (long) | Le Quéré et al. 2005 : `Nu` 8,860 ; `P/P₀` 0,8563 | `6 %` ; `1,5 %` | 9,321 (`5,2 %`) ; 0,8461 (`1,2 %`) |
| Idem, loi de Sutherland, 48 mailles (long) | 8,687 ; 0,9245 | `5 %` ; `0,5 %` | 9,020 (`3,8 %`) ; 0,9256 (`0,1 %`) |
| Écoulement entre une paroi et une dalle hors des mailles, 8 à 32 mailles | Poiseuille | `3e-3`, ordre 2 | `3,9e-2`, `9,8e-3`, `2,5e-3` |
| Réseau cubique de boules, `a/L = 0,2`, 12 mailles, puis 24 (long) | Série de Hasimoto : 2,154 | `10 %` ; `3 %` | 2,025 ; 2,119 (`1,6 %`) |
| Départ d'un ballon de densité 0,2, 16 et 24 mailles | `(1 − d) g / (d + ½)`, milieu infini | `3 %` | `0,6` et `0,3 %` |
| Boule lancée dans un fluide périodique | Quantité de mouvement constante | `2 %` | `0,9 %` |
| Cylindre chaud dans une boîte froide, `Ra = 10⁴` et `10⁵`, 32 mailles | Shu et Zhu × `π/2` : 5,09 ; 7,63 | `6 %` | 5,14 ; 8,03 (`5,2 %`) |
| Bille qui tombe, `Re = 4,1`, 4 puis 8 mailles par diamètre (long) | ten Cate et al. 2002 : 0,955 | `12 %` à 8 mailles | 1,176 (`23 %`) ; 1,043 (`9 %`) |
| Boule tirée, `Re = 10⁴`, 3 mailles de large | `Cx` 0,42 | `15 %` | 0,454 (`8 %`) ; 0,472 à 6 mailles |
| Cube tiré de face, idem | `Cx` 1,05 | Entre 0,5 et 1,1 | **0,634 (`40 %` trop faible)** ; 0,784 à 6 mailles |
| Panache turbulent, 24 mailles de haut (long) | Shabbir et George : 3,4 et 9,4 ; autres expériences 3,4 à 4,7 et 9,1 à 14,3 | 3,1 à 4,7 ; 6,5 à 11 | 3,72 ; **7,19 (`24 %` trop froid)**. Hors test, 32 mailles : 4,37 et 9,31 ; 16 mailles : 2,74 et 4,52 |
| 1 et 3 fils | Mêmes bits | Exact | Respecté |

La cavité à 64 mailles, mesurée une fois hors test, donne `3,2 %` d'écart sur le Nusselt des deux cas. Ni le Nusselt ni la pression ne convergent de façon régulière entre 32 et 64 mailles.

### Surface libre

[Fiche](../knowledge/physics/fluid-dynamics/free-surface.md) ; `crates/physics-fluids/tests/surface.rs`. Liquide sans viscosité ni tension de surface ; voir plus bas pour elles.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Eau au repos, six niveaux dans une maille de 0,1 m, 2 s | Vitesse nulle, `p = ρ g × profondeur` | `1e-9 m/s` ; `1e-5` si la surface passe exactement au centre des mailles | Respecté |
| Boule d'eau lancée, 3D, `0,4 s` | Vitesse exacte ; centre sur la parabole | `1e-9 m/s` ; `1 mm`, divisé par plus de 3 quand la maille est divisée par 2 | `2,8` puis `0,70 mm` |
| Vague stationnaire, bassin de 1 m, amplitude 4 mm, 5 périodes, 24 à 64 mailles | `cos(ω t)`, `ω² = g k tanh(k H)` | `1 %` de l'amplitude ; amplitude finale à `0,2 %` | `0,12` à `0,30 %` ; `0,15 %` |
| Vague en diagonale d'un bassin carré, 3D, 24 mailles, 3 périodes | Idem, `k = √2 π` | `1 %` ; `0,5 %` | `0,53 %` ; `0,21 %` |
| Goutte plane étirée sans pesanteur, 32, 64 et 128 mailles | Ellipse exacte, `ä = 2 ȧ² / (a (a⁴ + 1))` | Écarts divisés par plus de 2 à chaque raffinement, `1 %` à 128 | Aire déplacée `0,22`, `0,053`, `0,020 %` ; vitesse `5,3e-4`, `1,5e-4`, `5,9e-5` |
| Disque en rotation, un tour, 32 puis 64 mailles | Retour au départ | Moins de `1 %` de l'aire à 64 ; ordre supérieur à 1,3 | `0,63 %` ; ordre 1,86 |
| Effondrement d'une colonne haute (`n² = 2`), 32 mailles par base | Martin et Moyce 1952, tableau 2 | `5 %` sur le temps d'arrivée du front | `3,9 %` |
| Effondrement d'une colonne carrée (`n² = 1`), 32 mailles, puis 64 (test ignoré, 30 s en release) | Idem, tableau 1 | `5 %` jusqu'à `Z = 2,8` ; `15 %` jusqu'à `Z = 6` | `2,4` et `11,7 %` ; `2,6` et `12,5 %` |
| Éclaboussure 3D dans une boîte fermée | Volume constant, fractions entre 0 et 1 | `1e-9` | Respecté |
| 1 et 3 fils | Mêmes bits | Exact | Respecté |

**Colonne carrée.** La tolérance fixée avant le premier calcul, 10 % partout, n'est pas tenue. Raffiner ne réduit pas l'écart : il ne vient pas de la maille. Avec la viscosité de l'eau et l'adhérence au fond, à 32 mailles, l'écart maximal passe seulement de `11,7` à `10,6 %` (mesure ponctuelle, 26 décembre 2026) : le frottement sur le fond, d'abord tenu pour la cause probable, n'en explique qu'une petite part, du moins tel que cette grille le voit. La cause principale reste inconnue. Les temps sont recalés au premier point, `Z = 1,44`, comme dans l'article, car l'instant de départ n'y a pas été mesuré. Les deux tailles de colonne essayées par les auteurs diffèrent entre elles de 4 % vers `Z = 5`.

**Autres tolérances revues après exécution.** Vague : l'écart ne décroît plus régulièrement sous `0,3 %` ; la décroissance n'est exigée qu'entre 16 et 64 mailles. Boule lancée : critère remplacé par une convergence. Cas du niveau exactement au centre des mailles : `1e-5` au lieu de `1e-9`. Vague en diagonale : amplitude à `0,5 %` au lieu de `0,2 %`.

Refusés : masse volumique ou pesanteur invalides, fractions hors de [0 ; 1] ou en nombre faux, boîte sans surface, paroi mobile, durée nulle ou non finie.

### Liquides visqueux et tension de surface

[Fiche](../knowledge/physics/fluid-dynamics/free-surface.md) ; `crates/physics-fluids/tests/viscous.rs` et `tension.rs`, et `src/curvature.rs`.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Film sur un plan incliné, quatre épaisseurs, 8, 16 et 32 mailles | `u = g sin θ (H y − y²/2) / ν` | `1 %` de la vitesse de surface à 32 | `0,04 %` ; ordre 2 |
| Disque lancé en rotation d'ensemble, un tour, 0,1 et 10 Pa·s | Moment cinétique constant | `1 %` | `0,3` et `0,1 %` |
| Vague stationnaire en eau profonde, 64 mailles | Amortissement `2 ν k² (1 − √(ν k² / 2 ω))` | `5 %` | `1,1 %` ; `3,3 %` à 32, `25 %` à 16 |
| Boule tenue qui tourne, 3 et 5 mailles par rayon, boîte de 4 rayons | Couple de Stokes `8 π μ R³ Ω`, parois en plus | De `1` à `1,06` fois | `1,056` ; `1,029` |
| Boule tenue qui avance, même boîte | Force entre celles des sphères concentriques circonscrite et inscrite, `1,46` et `2,10` fois Stokes ; même force pour deux pas (0,2 et 0,05 s) | Dans les bornes ; `2 %` | `1,79` ; `0,2 %` |
| Boule libre lancée dans une goutte épaisse | Quantité de mouvement partagée | `10 %` | `2,7 %` |
| Colonne sur trois corps libres, de `1e-3` à `1e5` Pa·s | Pas d'emballement, volume | `7 m/s` ; `1e-5` | Respecté |
| Goutte ronde au repos, 8 mailles de rayon | Pression `σ/R` dans le plan, `2σ/R` sinon ; vitesse nulle | `3 %` ; `3 %` de `√(σ/ρR)` | `0,8` et `0,9 %` ; `0,1` et `1,8 %` |
| Goutte plane, 16 mailles de rayon | Rayleigh, `ω² = 6 σ / (ρ R³)` ; amplitude constante | Période à `3 %` ; `> 0,9` | `1,0 %` ; `0,99` |
| Goutte ronde, 8 mailles de rayon | `ω² = 8 σ / (ρ R³)` | Période à `4 %` ; `> 0,8` | `0,5 %` ; `0,96` |
| Ride, pesanteur et tension à parts égales, 32 et 64 mailles | `ω² = (g k + σ k³/ρ) tanh(k H)` | `1 %` ; `0,5 %` | `0,4` ; `0,1 %` |
| Courbure d'une boule et d'un cercle, 8 et 16 mailles | `2/R`, `1/R` | `3 %` au pire | `2,7` ; `2,9 %` |

Tolérances fixées ou ajustées après les premiers calculs. La boule de Stokes n'a pas été comparée à une valeur publiée pour une boîte : seulement encadrée.

### Corps dans un liquide

[Fiche](../knowledge/physics/fluid-dynamics/floating-bodies.md) ; `crates/physics-fluids/tests/bodies.rs` et `crates/physics-coupling/tests/floating.rs`. Mailles de 5 cm sauf mention contraire.

| Cas | Référence | Tolérance | Mesuré |
| --- | --- | --- | --- |
| Boule tenue, immergée ou à moitié | Eau immobile ; poids du liquide déplacé | `1e-8 m/s` ; `1 %` | Respecté |
| Pavé tenu, penché de 0,3 rad, à demi immergé | Force et moment exacts de la carène | `1 %` ; `2 %` | Respecté |
| Pavé et goutte en chute commune | Chute libre, sans rotation | `1e-8` | Respecté |
| Boule de densité 0,1 lâchée sous l'eau | Accélération `1,5 g` en milieu illimité (masse ajoutée `½ ρ V`) | `3 %` | Respecté |
| Boule de densité 0,5 | Reste à demi immergée, 1 s | `4 %` de maille | `2 %` |
| Boule lâchée de 10 cm | Volume, sans accumulation ; pas d'écart latéral | `5e-4` ; `1e-6 m` | `2e-4` |
| 1 et 7 fils | Mêmes bits | Exact | Respecté |
| Boule d'une simulation, lâchée de 5 cm | Même corps, liquide seul | `1e-6 m` | Respecté |
| Boule de densité 3, posée au fond | Appui = poids moins poussée | `5 %` | Respecté |
| Même boule, choc puis appui | Même vitesse dans le liquide et la simulation à chaque pas ; une passe une fois posée | `10⁻³ g Δt` | Respecté |
| Boule de densité 0,1 retenue sous un couvercle | Appui = poussée moins poids | `5 %` | Respecté |
| Boule de densité 1,5 qui coule 0,8 s, traînée d'un liquide à 0,1 Pa·s | Loi en milieu illimité, masse ajoutée comprise | De `0,82` à `1` fois sa vitesse | `0,86` (4 mailles par diamètre) |
| Boule lancée dans une goutte, avec traînée | Impulsion perdue = impulsion rendue | `1e-9 N·s` | Respecté |
| Trois corps libres sous une vague qui déferle, 2 s | Pas d'emballement | `7 m/s` au plus | Respecté |
| Six scènes de quatre corps lancés au hasard, qui se traversent, 1,2 s | Pas d'emballement | `15 m/s` au plus | Respecté |
| Corps ajouté puis retiré | Volume de liquide | `1e-9` ; `1e-6` | Respecté |

**Sphère de Kramer et al. (2021).** Diamètre 0,3 m, 7,056 kg, 0,9 m d'eau, lâchée au-dessus de son équilibre. Hauteurs en parts de la hauteur de lâcher ; mesures : essai 1. Un quart de sphère dans une cuve de 1,2 m de demi-largeur. Tolérances du test ignoré (12 mailles par diamètre, quelques minutes en release) : `1,5 %` sur les instants, `0,07` sur les hauteurs. Un test courant vérifie le premier creux à 8 mailles (`2 %`, `0,03`).

| Lâcher | Extremum | Mesuré | 8 mailles | 12 | 16 |
| --- | --- | --- | --- | --- | --- |
| 3 cm | Creux | `0,386 s ; −0,854` | `0,386 s ; −0,848` | `0,385 s ; −0,864` | `0,385 s ; −0,863` |
| 3 cm | Pic | `0,766 s ; 0,630` | `0,765 s ; 0,683` | `0,764 s ; 0,684` | `0,766 s ; 0,673` |
| 3 cm | Creux | `1,150 s ; −0,455` | `1,143 s ; −0,447` | `1,140 s ; −0,458` | `1,144 s ; −0,450` |
| 9 cm | Creux | `0,400 s ; −0,848` | `0,396 s ; −0,862` | `0,397 s ; −0,879` | — |
| 9 cm | Pic | `0,784 s ; 0,640` | `0,780 s ; 0,690` | `0,776 s ; 0,693` | — |
| 9 cm | Creux | `1,176 s ; −0,457` | `1,166 s ; −0,485` | `1,161 s ; −0,478` | — |
| 15 cm | Creux | `0,420 s ; −0,857` | `0,419 s ; −0,867` | `0,420 s ; −0,883` | `0,420 s ; −0,888` |
| 15 cm | Pic | `0,818 s ; 0,669` | `0,820 s ; 0,703` | `0,821 s ; 0,702` | `0,821 s ; 0,716` |
| 15 cm | Creux | `1,224 s ; −0,488` | `1,222 s ; −0,523` | `1,226 s ; −0,512` | `1,228 s ; −0,536` |

Seule la colonne à 12 mailles a été recalculée après la correction de l'emballement (sans traînée) ; celles à 8 et 16 datent d'avant. Sur la grande chute, élargir la cuve à 1,6 m change le premier creux de `0,002` et le pic de `0,007`. Le schéma ne converge pas exactement vers les mesures : à la grande chute, le premier creux s'en éloigne un peu en raffinant. Les extrema sont trop hauts, dans le sens attendu sans viscosité ; à cette chute, le code sans viscosité comparé dans l'article (FNPF) donne aussi un pic trop haut, `0,71`. Explication plausible, non démontrée. L'incertitude des mesures est d'environ `0,003`.

**Tolérances revues après exécution.** Volume : `5e-4` au lieu de `1e-4`. Équilibre : 2 mm au lieu de 1 mm. Celles de la sphère, de la traînée et de l'emballement ont été fixées après les premiers calculs.

## Réactions chimiques, feu et explosions

Fiches [réactions](../knowledge/physics/chemistry/reactions.md), [feu](../knowledge/physics/chemistry/fire.md) et [souffle](../knowledge/physics/fluid-dynamics/blast-waves.md) ; tests `crates/physics-chemistry/tests/reactions.rs`, `crates/physics-fluids/tests/{fire,blast}.rs`, `crates/physics-thermal/tests/skin.rs`. Tolérances de la flamme et du TNT fixées après mesure.

| Cas | Référence | Résultat |
| --- | --- | --- |
| Flammes sans perte : méthane, isooctane, dodécane | Cantera 3.2 : 2224,6, 2270,6 et 2276,3 K | Écart `1e-5` |
| Emballement d'une réaction d'Arrhenius | Cantera 3.2, délai | Écart `1e-5` |
| Combustible et fumée dans une boîte ; oxygène à l'extinction | Bilans ; part de masse 0,15 | 1 % ; 0,151 |
| Feu de méthane de 57,5 kW, brûleur de 30 cm, mailles de 10 cm (test long) | McCaffrey (1979), axe | Puissance 0,4 % ; de 0,25 à 1,45 m : échauffement de −39 à +14 %, vitesse de −16 à +17 % |
| Tube de Sod | Solution exacte | Écart moyen 0,0064, puis 0,0020 sur la grille fine |
| Choc réfléchi par un mur, par un solide | Solution exacte, 23,5 bar | 0,01 % ; 0,1 % |
| Explosion forte | Sedov | Front 3,8 puis 2,8 % trop loin |
| 1 kg de TNT à 0,9, 1,0 et 1,1 m, mailles de 3 cm | Díaz et Rigby (2022) | Pic 17, 12 et 7 % trop bas (tolérance 20 %) |
| Solide épais chauffé par un flux constant, 20, 40 et 60 s | Solution exacte de la conduction | Surface 2,6, 1,4 et 1,0 % trop froide |

## Nappe d'eau peu profonde

[Fiche](../knowledge/physics/fluid-dynamics/shallow-water.md) ; tests `crates/physics-fluids/tests/shallow.rs` et `apps/sandbox/src/scene.rs`. Écart moyen rapporté à la hauteur d'eau de départ. Tolérances fixées après les premières mesures, sauf celles des bilans.

| Cas | Référence | Résultat |
| --- | --- | --- |
| Barrage rompu sur sol sec, 100 puis 400 mailles | Ritter | 0,51 puis 0,13 % |
| Barrage rompu sur de l'eau, 100 puis 400 mailles | Stoker | 0,51 puis 0,13 % |
| Nappe qui tourne dans une cuvette, un tour, 40² puis 80² mailles | Thacker | 1,1 puis 0,33 % |
| Lac au repos autour d'une île | Immobile | Moins de `1e-10` m/s |
| Film visqueux sur une pente | `g sin α h² / 3ν` | `1e-5` |
| Flaque de 10 L versée doucement | Épaisseur imposée 3 mm | 2,55 mm |
| 40 inondations tirées au hasard, sol qui bouge, bords ouverts | Bilan de volume | `1e-9` ou mieux |
| Bac à sable : pavé de pin qui flotte | Archimède, tirant 0,150 m | 0,156 m |
| Bac à sable : mur de béton de 20 × 80 cm devant l'eau | Bascule calculée à 0,61 m d'eau | Immobile à 0,45 m, emporté à 0,75 m |
| Bac à sable : jet de 60 L sur une dalle de 2 × 2 m avec muret | Bilan de volume | `1e-9` ; rien sous la dalle, 7 L dessus, le reste au sol |
| Bac à sable : 40 cm d'eau dans un bassin bâti sur une dalle | Béton immobile, pin emporté | 0,00 m et 2,4 m |

## Deux liquides et liquide versé

[Fiche](../knowledge/physics/fluid-dynamics/two-liquids.md) ; tests `crates/physics-fluids/tests/layers.rs` et `apps/sandbox/src/scene.rs`. Tolérances fixées après les premières mesures.

| Cas | Référence | Résultat |
| --- | --- | --- |
| Pétrole au repos sur de l'eau | Immobile ; `ρ g h` des deux couches | Moins de `1e-6` m/s ; pression au fond à `1e-3` |
| Onde entre les deux liquides, 16, 32 puis 64 mailles | Théorie, avec l'inertie de l'eau partout | Période 7,2, 4,0 puis 2,6 % trop longue (tolérance 3 %) |
| Pétrole mêlé à 30 % autour d'un cube qui flotte, 12 s | Séparation, volume conservé | Moins de 2 % au fond, plus de 90 % en surface |
| 60 L versés près d'un corps, sous du pétrole | Bilan de volume | `1e-3` |
| Gerbes de 0,4 L à 2, 5, 10 et 20 m/s, trois angles | Eau au plus 25 % plus rapide que la gerbe, chute en plus ; volume | 14 % au pire (41 % et plus sans la projection) ; volume à `1e-9` m³ |
| Bac à sable : jet de 60 L dans les cinq bassins | Volume gagné | 0,1 % en eau et pétrole ; tout part en vapeur sur la lave et le métal |
| Bac à sable : plaque d'acier au-dessus d'un feu | Échauffement au-dessus réduit de plus de moitié | 369 K au lieu de 662 K |

## Principes et machines

[Fiche](../knowledge/physics/thermodynamics/heat-engines.md) ; tests `crates/physics-thermal/tests/principles.rs` et `apps/sandbox/src/scene/machine.rs`. Tolérances de la centrale à vapeur fixées après la première mesure.

| Cas | Référence | Résultat |
| --- | --- | --- |
| Huit transformations lentes | `ΔU = W + Q` ; `−∫ p dV` et `∫ T dS` numériques | `1e-12` ; `1e-5` de l'énergie |
| Détente de Joule | `m r ln 2` créés | `1e-12` |
| Pression quadruplée puis rendue d'un coup | Entropie créée, retour plus chaud | Oui, plus de 20 % |
| Carnot, Otto, Diesel, Brayton, Stirling avec et sans régénérateur | Rendements idéaux | `1e-11` |
| Entropie créée par ces cycles | Travail perdu face à Carnot, sur `T_f` | `1e-12` J/K |
| Carnot à l'envers, 275 et 310 K | 7,857 et 8,857 | `1e-10` |
| Mouvement perpétuel, chaleur toute en travail, froid vers chaud, 51 % pour 50 | Refusés, avec le bon principe | Oui |
| Entropie de l'eau, du CO₂ et du fer | Somme de `dh/T` | `1e-8` |
| Glace à −10 °C dans autant d'eau à 30 °C | 0 °C, 31,5 % de la glace fondue | `1e-5` ; `1e-4` |
| Centrale à vapeur, 3 MPa, 350 °C, 75 kPa | Exercice publié : 26,0 % ; 712,8 et 2 728 kJ/kg ; vapeur 0,886 | 25,8 % ; 680 et 2 636 kJ/kg ; 0,859 |

## Gaz enfermé

[Fiche](../knowledge/physics/thermodynamics/enclosed-gas.md) ; tests `crates/physics-thermal/tests/enclosed.rs` et `steam.rs`, `crates/physics-coupling/tests/cavity.rs` et `apps/sandbox/src/scene/chamber.rs`. Tolérances des scènes fixées après la première mesure.

| Cas | Référence | Résultat |
| --- | --- | --- |
| Compression en petits pas | `p V^γ` constant | `1e-12` |
| Vidange d'un réservoir par un col sonique | Loi exacte | 0,02 % ; tolérance 1 % |
| Boîte droite : volume et aires | Géométrie | `1e-15` ; tolérance 1 % |
| Boîte inclinée | Géométrie ; force et moment nets nuls | 0,03 et 0,7 % ; `1e-12` |
| Piston rond dans un puits carré : fentes | (Jeu − 2 mm) × périmètre | moins de 10 % ; tolérance 10 % |
| Piston de PTFE de 68 kg, fond chauffé, avec de l'air puis de l'eau | Surpression : son poids sur 0,16 m² | Moins de 3 % (air) ; 0,02 % (eau) ; tolérance 3 % |
| 1 kg d'eau dans 0,1 m³, de 25 à 150 °C | Table de vapeur (de mémoire) : 4,76 bar, titre 0,253, 1 009 kJ | 4,77 bar ; 0,242 ; 990 kJ |
| Marmite percée, 20 kW | 100 °C ; vapeur `Q / L` | 100,2 °C ; 0,1 % |
| Détente puis compression lentes de vapeur | Énergie rendue en travail, retour au départ | `1e-6` ; `1e-3` K |
| 4 L versés au jet, couvercle de pin posé | Bout à 100 °C | 100,3 °C au plus ; tolérance 2 °C |
| Même marmite, couvercle de verre collé de 2 cm | Éclate et souffle | À 2,48 bar |
| Piston de 10 cm de haut, 250 kg sur un coin | Air comprimé de son poids ; se coince en acier | PTFE 3 % sous le compte ; acier : 2 % de la charge passe |
| Boîtes de 6 cm et de 2,4 m de côté | Volume | Exact ; tolérance 2 % |
| Boîte soudée chauffée de 42 °C | `p / T` constant | `1e-3` |
| Couvercle d'acier posé, 98 kg | S'ouvre à 6 016 Pa | 6 458 Pa au plus, 7 % de plus ; tolérance 10 % |
| Couvercle de verre de 80 cm de portée, 2 et 1 cm | Pression de rupture en carré de l'épaisseur : rapport 4 | 46,2 et 11,6 kPa : 3,99 ; accepté de 3 à 5 |

Eau enfermée, ajouts :

| Cas | Référence | Résultat |
| --- | --- | --- |
| Détente d'eau bouillante de 10 et 5 bar à 1 bar | Tables de vapeur : 55,65 et 29,5 kJ/kg | 55,4 et 29,7 : 0,4 et 0,7 % ; titre à 2 % |
| Vidange par une fente verticale | Formule intégrée : 13,96 L restants | 13,75 L |
| Bois dans une cuve fermée | Archimède | À moins de 15 % ; l'acier reste au fond |
| Piston lancé | Un joint qui frotte l'arrête | 18, 9 puis 0,3 mm en 1,5 s |
| Soupape chargée pour 30 kPa sur une chaudière trop chauffée | Pression limitée par son poids | 28,9 kPa au plus, levée de 9 mm ; accepté de 95 à 115 % |
| Machine à soupapes, 120 s simulées, dont une centaine sans démarreur ; 80 s dans le test | Plus vite que les 4 rad/s du démarreur, par la vapeur seule ; chaudière tenue par son poids | 91 tours en 120 s, 7,8 rad/s au plus à la fin, 66 kPa au plus, rien de cassé ; accepté dès 40 tours en 80 s, 4,8 rad/s et sous 90 kPa. Contrôle de bon fonctionnement, sans référence publiée |
| Plaque sur le trou entre deux boîtes, 20 kPa dessus ou dessous | Plaquée, ou soulevée | 20,0 kPa tenus ; levée de 1 cm, écart final 2,7 kPa |
| Cloison retirée puis remise entre deux boîtes | `p V` ajoutés, puis détente dans la place de la plaque | Moins de 0,1 % ; tolérance 2 % |
| Échange entre deux volumes par un orifice | Débit isentropique ; masse et énergie conservées | 1 % |

## Liaisons par contacts

[Fiche](../knowledge/physics/mechanics/contact-joints.md) ; tests `apps/sandbox/src/scene/drive.rs` et `crates/engine-core/src/geometry.rs`. Tolérances fixées après la première mesure.

| Cas | Référence | Résultat |
| --- | --- | --- |
| Engrenage de 12 et 24 dents | Rapport −1/2 | −0,500 ; tolérance 0,01 |
| Came d'écart 6 cm | Course 12 cm | 12,3 cm ; tolérance 5 mm |
| Levier, 13,5 kg contre 53,8 kg | Le bras long l'emporte | Charge levée de 2,6 cm |
| Axe visé à 2 cm du centre d'un trou de 10 cm | Centré, diamètre 9,9 cm, libre | À moins de 3 mm |
| Machine à vapeur, 16 s sans démarreur | Plus vite que les 4 rad/s du démarreur | 7,1 rad/s, 16,4 tours (test long) |
| Axe presque aligné dans son trou, 20 000 poses | Écart qui sépare vraiment | `1e-6` m ; sans la correction, le calcul ne finit pas |

Essais non gardés comme tests : axe en PTFE lancé, freiné à 10,8 rad/s² pour 10,0 en théorie ; bielle-manivelle à 1 ou 2 mm de sa géométrie, tenue des deux côtés.

## Oxydoréduction

[Fiche](../knowledge/physics/chemistry/redox.md) ; tests `crates/physics-chemistry/tests/redox.rs`, `apps/sandbox/src/scene/{pile,alkali}.rs`. Tolérances des potentiels, de la vitesse du sodium et de la durée de la bille fixées après la première mesure.

| Cas | Référence | Résultat |
| --- | --- | --- |
| 132 réactions entre 12 couples, en milieu acide et basique | Atomes et charge | Exact |
| Potentiels standard de 14 couples | OpenStax, annexe L | De 0 à 15 mV ; fer 38 mV, les deux tables diffèrent |
| `ln K` de H₂ + ½ O₂, par les ions et par les gaz | Deux jeux de données indépendants | `2e-4` |
| Argent déposé par un coulomb | 1,118 mg | `6e-6` |
| Pile Daniell vidée à 99,9 % dans 10 Ω | Intégrale de `F dx / I`, calculée à part | `2e-7` de la charge |
| Pile en court-circuit jusqu'au bout | Loi d'action de masse ; enthalpie | `ln K` à `1e-6` ; `1e-9` |
| Pile de concentration | `exp(−t/τ)` | `9e-5` |
| Pile débitée puis rechargée | Énergie conservée, plus coûteuse à recharger | `1e-3` du reste |
| 0,441 g de sodium | 0,0096 mol de dihydrogène mesurés | `2e-3` |
| Vitesse du sodium, 20 à 60 °C | Ashworth, cinq mesures | 6 à 12 % |
| Bille de sodium de 0,1 g à 20 °C | Environ 30 s, essai scolaire | 28 s |

## Circuits électriques

[Fiche](../knowledge/physics/electromagnetism/circuits.md) ; `crates/physics-electromagnetism/tests/circuits.rs` et `apps/sandbox/src/scene/circuit.rs`.

| Cas | Référence | Tolérance |
| --- | --- | --- |
| Série et parallèle | Loi d'Ohm | `1e-12` A |
| Pont de Wheatstone, équilibré ou non | Formule de Thévenin | `1e-9` et `1e-8` A |
| Cube de douze résistances de 1 Ω | 5/6 Ω entre coins opposés | `1e-12` |
| Réseau quelconque, 60 nœuds, 1 µΩ à 1 Ω | Courants nuls en somme ; énergie fournie égale à la chaleur | `1e-8` ; `1e-9` |
| Résistivités entre les points inscrits | Autres points des mêmes tables | 1 % |
| Tension de fusion d'un contact, cuivre et argent | 0,43 et 0,37 V (Holm, de mémoire) | 0,02 V |
| Barre d'inox dans la scène `circuit` | Chaleur reçue égale à celle qu'elle rayonne et cède à l'air | 3 % (mesuré : environ 1 510 K) |
| Barre de plomb à sa place | Elle fond et coupe ; le cuivre tient | Exact |

## Aimants et courants

[Fiche](../knowledge/physics/electromagnetism/magnetism.md) ; `crates/physics-electromagnetism/tests/magnets.rs` et `apps/sandbox/src/scene/magnetism.rs`.

| Cas | Référence | Tolérance |
| --- | --- | --- |
| Champ sur l'axe d'un aimant pavé | Formule des fabricants | `1e-3` |
| Forces de deux aimants l'un sur l'autre | Opposées, moments compris | `1e-12` |
| Aimant contre une plaque de fer | Aimant image | 6 à 14 % mesurés ; avec le découpage du jeu, 0,79 / 0,85 / 0,90 / 0,92 fois l'image à 0,5 / 3 / 10 / 25 mm |
| Aimant et fer, ou deux aimants, qui se recouvrent de 0,01 à 0,5 mm | Force au contact | 10 % |
| Scène `aimant`, 3 s à côté de 2 200 A | Ce qui est collé le reste | Moins de 5 mm |
| Inox et cuivre devant un aimant | Aucune force | Exact |
| Self d'une barre droite de section carrée | Ruehli, 1972 (formule de mémoire) | 3 % |
| Mutuelle de deux boucles éloignées | Deux dipôles | 2 % |
| Établissement du courant dans une boucle | `E/R (1 − e^(−tR/L))` | 0,2 % |
| Seconde boucle quand la première s'ouvre | Flux conservé | 0,1 % |
| Puissance de Foucault dans une plaque carrée | Analogie avec la torsion (Prandtl) | 10 % |
| Bobine à noyau ouverte à plus de 500 A | Étincelle, courant dans l'anneau voisin | 10 J mesurés |
| Première fermeture, avec et sans noyau | Le noyau retient plus le courant | Manque au premier pas plus que doublé |
| Une batterie, puis quatre en série, contact qui s'ouvre | Arc seulement au-dessus de 13 V | Exact |
| Aimant rapide sur une plaque de cuivre | Reitz, 1970 | Traînée 20 % à `0,1 w`, 10 % à `w`, 25 % à `3 w` ; portance 10 % ; chaleur égale au travail à 2 % |
| Aimant et plaque libres | Ils finissent ensemble, quantité de mouvement gardée | `1e-6` |
| Plaque isolée quand un courant voisin s'arrête | Charge qui y tourne : `∫ J dt = −σ ΔA` | 5 % (mesuré : 0,1 %) |
| Trois corps libres, un aimant entre deux plaques ou l'inverse | Somme des forces nulle, ils finissent ensemble, élan gardé pendant 100 pas | `1e-9` N ; `1e-3` de l'élan (mesuré : `1e-4`) |
| Quarante aimants et cubes d'acier en tas, huit départs (essai long) | Tout se calme | Moins de 0,1 m/s après 12 s |
| Source, résistance et diode ; cellule en court-circuit et à vide | Loi de Shockley résolue par dichotomie | 10⁻⁶ V ; 0,01 A |
| Courant solaire du silicium, de l'AlInGaP et de l'InGaN sur 100 cm² | 4,0, 1,55 et 0,32 A (spectre ASTM G173) | 0,01 A |
| Transistor en émetteur commun, NPN et PNP ; deux en cascade | Ebers et Moll résolu par dichotomies ; `β² + 2β` | 10⁻⁵ V ; 0,15 % |
| Canal à effet de champ N et P, dans les deux sens | Loi quadratique résolue à la main | 10⁻⁵ A |
| Condensateur chargé à travers une résistance au carbone | `U (1 − e^(−t/RC))` | 0,3 V sur 12,7 V |
| Aimant calé de biais sur un bloc d'acier | Tenu par son arête, sans traverser | Plus de 20 fois son poids (mesuré : 52) ; 1 mm |
| Boule d'acier sur un aimant | Tenue par un seul point, sans traverser | Plus de 7 fois son poids au lieu de 5,9 ; 0,5 mm |
| Barre rouillée de 10 µm sur une batterie de 12 V | Aucun courant ; il passe à 0,3 µm | Exact |
| Tige d'acier trempé de 30 cm, aimant retiré | Elle reste aimantée ; un cube non | 0,09 T et 0,007 T mesurés |
| Aimant dans un tube de cuivre | Vitesse limite calculée, 0,043 m/s | 0,047 m/s ; chaleur à 1,3 % du travail du poids |
| Roue de Faraday, deux orientations | Tourne après 0,75 s et 2 s | Plus de 3 rad/s (mesuré : 4,7) |
| Barre sur les rails, 2 200 A | Poussée loin de la batterie, plus de 10 N ; somme des forces nulle | 15 % |

## Mélanges, corrosion et batteries

Fiches [mélanges](../knowledge/physics/chemistry/mixtures.md), [corrosion](../knowledge/physics/chemistry/corrosion.md) et [oxydoréduction](../knowledge/physics/chemistry/redox.md) ; tests `crates/physics-chemistry/tests/{mixtures,salts,fires}.rs`, `apps/sandbox/src/scene.rs`, `apps/sandbox/src/scene/{beaker,pile,alkali}.rs`.

| Cas | Référence | Tolérance |
| --- | --- | --- |
| pKa acétique, ammonium, carbonique (deux) | 4,76 ; 9,25 ; 6,35 ; 10,33 | 0,01 à 0,02 |
| Solubilité du chlorure d'argent, de la calcite | 9,75 ; 8,48 | 0,02 ; 0,2 (les tables NBS donnent 8,30 pour la calcite) |
| Acide fort dans la soude, six points | Solution exacte en `asinh` | `1e-6` en pH |
| Acide acétique, tampon, ammoniaque à 0,1 mol/L | pH 2,88 ; 4,76 ; 11,12 | 0,01 à 0,02 |
| Craie dans le vinaigre | Bilans du carbone et de la charge | `1e-9` mol |
| Élément au plomb ; lithium-fer-phosphate | 2,04 V ; 3,32 V | 0,01 V |
| Aluminothermie | 851,5 kJ | 0,1 kJ |
| Acier en C5, 10 et 50 ans, 130 µm la première année | 433 et 1 112 µm (loi ISO 9224) | 1 µm |
| Sodium de 8 cm dans 40 cm d'eau à 20 °C, pendant 20 s | Au moins 90 g perdus, de 1 à 3 explosions ; au sec, moins de 1 % perdu | Mesuré : 1 explosion |
| Zinc en grains dans un excès d'acide | Loi exacte des grains qui rapetissent, `r²` linéaire | 1 % à mi-temps |
| Craie en poudre dans le vinaigre | Même équilibre que le mélange immédiat | `1e-6` en pH |
| Métaux qui brûlent en bloc | Lithium, sodium et magnésium seulement | Exact |
| Cube de magnésium de 6 cm et cube d'acier, 10 s de chalumeau | Le magnésium perd plus de la moitié de sa masse, l'acier rien | Mesuré : reste 0,16 kg sur 0,38 |
| Acier dans la mer, 25 ans | 0,90 mm (EN 1993-5) | Exact |
| 21 produits de solubilité | OpenStax, annexe J (sulfate de baryum écarté : 2,3e-8 contre 1,1e-10 dans les tables NBS) | Facteur 100 |
| Chaleur de dissolution, soude et nitrate d'ammonium | −44,51 et +25,69 kJ/mol (tables NBS) | 0,05 kJ/mol |
| Toutes les paires de 101 composés neutres | Atomes et charge conservés | `1e-9` mol |
| Grain de magnésium de 120 µm | 16,8 ms mesurés | Facteur 2 (calculé : 29,6) |
| Poudres de 20 µm | Toutes brûlent sauf le cuivre ; aucun bloc de fer ou d'aluminium | Exact |
| Batterie au cobalt au four | Limite mesurée entre 145 et 155 °C | Moins de 15 K à 145, plus de 100 K à 155 |
| Batterie au phosphate au four | Moins de 50 K à 185 °C ; environ 150 K à 218 °C | 75 à 180 K à 218 °C (calculé : 96) |
| Usure du lithium-fer-phosphate | Loi en `Ah^0,55` | `1e-9` |
| 100 g de sodium près de boîtes de 60 g | Poussées de plus de 2 cm | Mesuré : 1 à 38 cm |

## Radioactivité

Cas, références et tolérances : [fiche](../knowledge/physics/nuclear/radioactivity.md), section « Vérification ». Cobalt 60, 1 g, à 1 m : `12,6 Gy/h` sans écran, environ `0,96` derrière 5 cm de plomb, `2,3` derrière 20 cm de béton (photons diffusés compris).

## Neutrons, fission, plasmas et fusion

Cas, références et tolérances : sections « Vérification » des fiches [neutrons](../knowledge/physics/nuclear/neutronics.md) et [plasmas](../knowledge/physics/plasma/plasmas-and-fusion.md).

## Atomes et molécules

[Fiche](../knowledge/physics/molecular/molecules.md). Tests : `crates/physics-molecular/src/tests.rs`. Les valeurs mesurées sont écrites de mémoire.

| Cas | Référence | Tolérance |
| --- | --- | --- |
| H2 : fréquence, et période de la dynamique | `ω = √(k/μ)`, solution exacte | `1e-4` ; écart après une période sous 1 % de l'amplitude |
| Gradient analytique | Différences finies (glycine, benzène, H2SO4, PH3) | `1e-5` relatif |
| Longueurs : eau, méthane, ammoniac, CO2, éthane, éthylène, acétylène, benzène | Mesures | `0,04` Å (CO2 : `0,05`) |
| Angles : eau, ammoniac, méthane, CO2, SF6 | Mesures ou géométrie idéale | 0,5 à 3 degrés |
| Barrière de rotation de l'éthane | 2,9 kcal/mol mesurés | `0,4` kcal/mol |
| Vibrations de l'eau | 1595, 3657, 3756 cm⁻¹ mesurés | 25 % (pliage), 15 % (liaisons) |
| Glycine à 300 K, 5 ps | Énergie totale conservée | 1 % de l'énergie apportée |
| Dimère de l'eau | `O···O` 2,98 Å, 5 kcal/mol mesurés | 0,3 Å ; 2,5 kcal/mol |
| CO, ozone, ammonium | 1,128 Å ; 116,8° ; 109,47° | 0,08 Å ; 8° ; 2° |
| PF5, XeF4 | Bipyramide trigonale, plan carré | 4° ; 6° sur la somme |
| NaCl, MgO : densité et fusion | 2165 et 3580 kg/m³ ; 1074 et 3125 K | 200 et 300 kg/m³ ; 80 et 400 K (fusion calée sur ces deux sels) |
| Éthanol (Joback et Zhao) | Ébullition 351 K, 789 kg/m³ | 25 K ; 80 kg/m³ |
| Méthane : combustion | 50 MJ/kg | 2 MJ/kg |
| Eau oxygénée : tenue | Calculée 411 K | 5 K |
| Chaleur et liaisons | Eau à 300 K intacte ; H2O2 à 5000 K se rompt | Exact |

Matières créées dans le monde (`cargo test -p sandbox created`) : un alliage d'étain fond au chalumeau, le trinitrobenzène détone, la glycine brûle, l'éthanol se verse sans mouiller. Ce sont des vérifications de comportement, pas des comparaisons à des mesures.
