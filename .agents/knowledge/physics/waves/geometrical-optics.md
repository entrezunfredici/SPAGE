# Lumière : optique géométrique

**Objectif.** Émission, propagation, réflexion, réfraction, dispersion et absorption de la lumière à l'échelle des objets. Le solveur donne la puissance reçue par chaque corps (échauffement) et la luminance vue par un observateur (image).

**Lien avec les ondes.** C'est la limite de l'équation d'onde quand les objets sont grands devant la longueur d'onde (`≈ 0,5 µm`). Le [solveur d'ondes](linear-waves.md) reste l'outil des phénomènes ondulatoires.

## Équations et unités

| Symbole | Grandeur | Unité |
| --- | --- | --- |
| `λ` | Longueur d'onde dans le vide | m |
| `n`, `k` | Indice et extinction ; `N = n + i k` | — |
| `α` | Coefficient d'absorption | 1/m |
| `T` | Température | K |
| `B(λ, T)` | Luminance spectrale du corps noir | W/(m²·sr·m) |
| `Rs`, `Rp` | Parts réfléchies, polarisations perpendiculaire et parallèle | — |

```text
Snell-Descartes   n₁ sin θ₁ = n₂ sin θ₂ ; réflexion totale si n₁ sin θ₁ > n₂
Fresnel           Rs = |(n₁ cos θ₁ − N₂ cos θ₂) / (n₁ cos θ₁ + N₂ cos θ₂)|²
                  Rp = |(N₂ cos θ₁ − n₁ cos θ₂) / (N₂ cos θ₁ + n₁ cos θ₂)|²
Beer-Lambert      P(d) = P₀ exp(−α d)
Lambert           intensité renvoyée ∝ cos θ
Sellmeier         n² = 1 + Σ B λ² / (λ² − C)
Planck            B(λ, T) = 2 h c² / (λ⁵ (exp(h c / (λ k T)) − 1))
Stefan-Boltzmann  M = ε σ T⁴
Kirchhoff         un corps émet la part de B qu'il absorberait
Facettes (GGX)    D(m) = 1 / (π aₓ a_y (mₓ²/aₓ² + m_y²/a_y² + m_z²)²)
Métal dépoli      f = R(v·m) D(m) G(v, l) / (4 cos θ_v cos θ_l)
```

## Hypothèses et limites

- **Pas d'effet ondulatoire** — ni diffraction, ni interférences (bulles de savon, couches minces).
- **Lumière non polarisée** à chaque surface : `R = (Rs + Rp) / 2`. La polarisation acquise à une surface est oubliée à la suivante : faux pour une pile de vitres vues en biais ou des filtres polariseurs. Exact en incidence normale.
- **Propagation instantanée** : le temps de trajet n'est pas compté.
- **Surfaces** : mates, transparentes polies, ou métalliques polies, satinées ou brossées (`Finish`, pentes `aₓ`, `a_y` des facettes, de 0,001 à 1). Pas de verre dépoli, de diffusion dans la masse (brouillard, lait, peau), de rouille ni de fluorescence.
- **Métal dépoli : une seule réflexion entre facettes.** La lumière qui en toucherait une seconde est comptée absorbée : un métal très rugueux est un peu trop sombre.
- **Fresnel sans absorption pour les corps transparents** : valable tant que `α λ ≪ 1`.
- Milieu ambiant uniforme et sans absorption : ni atmosphère, ni mirage.
- Deux corps en contact sont **collés optiquement**, sans film d'air ; s'ils se recouvrent, le premier ajouté l'emporte. L'écart sous lequel deux surfaces sont confondues est `1e-10 × (1 + plus grande coordonnée)` m.
- Un rayon qui tombe **exactement** sur une arête, ou à moins de cet écart, peut sortir sans être réfracté. Probabilité négligeable pour un tirage, pas pour un rayon posé à la main sur des cotes rondes.
- Propriétés hors de leur table : valeur du bord. Un corps noir à basse température émet surtout dans l'infrarouge lointain, où ces valeurs ne sont pas des mesures.
- Les indices de l'eau (par rapport au vide) et du N-BK7 (par rapport à l'air) n'ont pas la même référence : écart de `3e-4`.
- `Scene::set_temperature` ne sert qu'à `radiance`. Pour chauffer d'autres corps, une source explicite est nécessaire (`Source::hot_sphere`).

## Méthode numérique

Suivi de rayons par tirage aléatoire (Monte-Carlo). Intersections exactes avec les formes du moteur (boule, pavé, cylindre, capsule, polyèdre convexe, plan, assemblages) et avec les surfaces fermées en triangles (`Scene::add_mesh`), non convexes comprises. Un maillage non fermé n'est pas détecté.

- À chaque surface, un tirage choisit entre réflexion et passage selon `R`. L'absorption en volume tire une distance `−ln(u) / α`.
- `Scene::illuminate` : des sources vers les corps, par paquets d'énergie égale. La puissance est conservée aux arrondis près : absorbée + partie + abandonnée = émise. Erreur statistique `√(p (1 − p) / N)` sur une part `p`.
- `Scene::radiance` : de l'observateur vers les sources, avec les mêmes tirages. Par réciprocité, un rayon absorbé par un corps ramène `B(λ, T)` de ce corps ; un rayon sorti ramène la luminance du ciel. Une petite lampe est rarement touchée au hasard : image bruitée.
- **Soleil** (`Sun`) : disque à l'infini, de demi-angle et de luminance donnés. Depuis chaque surface mate, un point du disque est visé directement ; s'il est caché, rien n'est compté. Pour ne pas le compter deux fois, un rayon qui sort vers le soleil juste après une surface mate l'ignore. À travers le verre ou par reflet, le soleil reste trouvé au hasard : sans biais, mais l'ombre d'un verre est lente à se préciser et parsemée de points brillants.
- Un rayon est abandonné après 1000 rencontres, et sa puissance comptée à part.
- Le spectre du corps noir est tiré exactement par `x³/(eˣ − 1) = Σ x³ e^(−j x)`.
- Une suite aléatoire par paquet : mêmes bits quel que soit le nombre de fils.
- Coût proportionnel au nombre de corps : pas de structure d'accélération.

- **Métal dépoli** : la facette est tirée parmi celles que voit le rayon. Le soleil y est à la fois visé et trouvé au hasard, les deux estimations étant pondérées par leur densité.

**Sur la carte graphique** (`apps/sandbox/src/tracer.wgsl`) : même modèle, en `f32`, pour l'image seulement ; `physics-optics` reste la référence. Différences : écart entre surfaces confondues `2e-5 × (1 + plus grande coordonnée)` m, abandon après 64 rencontres, autre suite aléatoire, pas de capsule (repli sur le processeur). L'absorption, la première perte et les pertes faibles allègent le parcours au lieu de l'arrêter au hasard : même moyenne, moins de bruit.

**Lumière en direct** (`apps/sandbox/src/live.rs`, `live.wgsl`) : un parcours par pixel et par image, puis débruitage dans l'esprit de SVGF (Schied et al. 2017). C'est un affichage, **pas une mesure** :

- Mémoire : chaque pixel garde la moyenne des images où l'on voyait le même endroit du même corps, 4096 au plus si rien ne bouge, 64 si la caméra bouge, 16 si un corps bouge. Une ombre en mouvement traîne donc un peu.
- Un seul parcours porte les trois couleurs. Au premier verre, une couleur tirée au hasard continue seule, comptée trois fois ; un verre vu directement garde un parcours par couleur. Une fois sous la moitié de la lumière de départ, le parcours s'arrête au hasard, compensé : la moyenne reste celle de la photo.
- Un point qui a au moins 8 images en mémoire n'est refait qu'une image sur 4, par carrés de 8 × 8 pixels ; un changement de lumière y arrive donc avec un peu plus de retard.
- Filtre à trous, 5 tours de 5 × 5 voisins semblables (corps, plan, normale), d'autant plus fort que l'erreur estimée est grande. Miroirs et verres sont suivis jusqu'à la surface qu'ils montrent.
- Éclats plafonnés, de moins en moins à l'arrêt : les taches de lumière sous les verres manquent en mouvement et arrivent lentement ensuite.
- Écarts avec l'article : mémoire non filtrée, plus longue à l'arrêt, estimation spatiale de la variance jusqu'à 8 images.

## Catalogue de matières mesurées

`Surface::measured` (`crates/physics-optics/src/catalog.rs`), rempli depuis la base refractiveindex.info :

- **Métaux polis et propres**, `n` et `k` de 0,4 à 0,7 µm au moins : Li, Be, Na, Mg, Al, K, Ca, Ti, V, Cr, Mn, Fe, Co, Ni, Cu, Rb, Zr, Nb, Mo, Rh, Pd, Ag, In, Cs, Lu, W, Os, Ir, Pt, Au, Pb, Bi, Sc, Y, Ru, Hf, Ta, Re, Gd, Tb, Dy, Ho, Er, Tm, Th, U, laiton à 30 % de zinc, acier inoxydable austénitique. L'auteur de chaque table est noté dans le code. Éclaircir les tables change la part réfléchie de face de `0,012` au plus (rubidium), `0,008` ailleurs.
- **Part réfléchie seule**, lue de 1,75 à 3,1 eV : Zn, La, Pr, Nd, Sm, Eu, Yb, Am. `n = 1` et `k = 2 √(R / (1 − R))` la restituent de face ; en biais, c'est une approximation.
- **Verres et cristaux** : verre sodocalcique clair et borosilicate, avec leur absorption ; silice, quartz, corindon, diamant, fluorite, calcite, sel, sans absorption (cristal pur). Indices par rapport à l'air, rayon ordinaire seul.

Réserves :

- **Dispersion entre auteurs** : deux mesures du même métal diffèrent couramment de quelques centièmes en part réfléchie, 0,1 pour le cuivre, 0,18 pour le titane (Johnson et Christy contre Palm). Le poli, l'oxydation et le dépôt comptent.
- **Tables Werner 2009 écartées** : tirées de pertes d'énergie d'électrons, elles rendent les métaux bien plus réfléchissants que les mesures optiques (fer à 550 nm : 0,88 contre 0,51 ; molybdène : 0,96 contre 0,58). Pour le tantale, 0,84 contre 0,36. Du zinc de Querry (`n` ≈ 13, peu crédible), seule la part réfléchie est reprise.
- **Compendium de Weaver** (Sc, Y, Ru, Hf, Ta, Re, lanthanides sauf Lu, Th, U, Am) : tables numérisées recopiées. Pour Gd, Tb, Dy, Ho, Er et Tm, les colonnes `k` et `R` sont abîmées : `n` et `k` recalculés depuis `ε₁` et `ε₂`. Le samarium y est anormalement sombre, peut-être oxydé.
- **Sans mesure retenue dans le visible** : étain, gallium, cadmium, strontium, baryum, thallium, cérium, technétium, prométhium, polonium, radium, actinides autres que le thorium, l'uranium et l'américium ; bronze, cupronickel.
- Biréfringence ignorée : la calcite ne dédouble pas les images.

Choix du bac à sable (`photo.rs`), qui ne sont **pas** des mesures : aciers et fonte pris pour du fer, alliages d'aluminium et de titane pour leur métal de base ; métal sans mesure doté de sa couleur affichée comme part réfléchie de face (`n = 1`, `k = 2 √(R / (1 − R))`) ; teinte de l'améthyste, du rubis, du saphir, de l'émeraude, de la topaze, du grenat, de la fluorite, de la calcite, du sel et de l'obsidienne tirée de la couleur affichée ; bois, pierres et décor mats, de leur couleur affichée ; état de surface par matière (aciers brossés, fonte, plomb, zinc et alliages satinés, le reste poli). Indices de l'émeraude, de la topaze, du grenat (almandin) et de l'obsidienne : milieu d'un intervalle de table gemmologique, sans dispersion.

**Cas de référence** — « Lumière » dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `crates/physics-optics` ([ADR 0027](../../../design/adr/0027-geometrical-optics.md)). Implémenté et vérifié. Affiché par le mode photo du bac à sable (`apps/sandbox/src/photo.rs`, `tracer.rs` pour la carte graphique). Pas de couplage thermique. `examples/image.rs` produit une image de contrôle.

## Sources

Consultées le 24 décembre 2026 :

- M. Pharr, W. Jakob et G. Humphreys, *Physically Based Rendering*, 4ᵉ éd. : [réflexion, réfraction et Fresnel, métaux compris](https://pbr-book.org/4ed/Reflection_Models/Specular_Reflection_and_Transmission.html) (§ 9.3.3 à 9.3.6, éq. 9.2 à 9.7) ; [émission](https://pbr-book.org/4ed/Radiometry,_Spectra,_and_Color/Light_Emission.html) (Planck éq. 4.17, Kirchhoff 4.18, Stefan-Boltzmann 4.19, Wien 4.20).
- Même ouvrage, [facettes et métaux dépolis](https://pbr-book.org/4ed/Reflection_Models/Roughness_Using_Microfacet_Theory.html) (§ 9.6).
- J. H. Weaver, [compendium de propriétés optiques des métaux](https://jhweaver.matse.illinois.edu/optical-prop/periodic-opticalprop.html).
- C. Schied et al., [*Spatiotemporal Variance-Guided Filtering*](https://cg.ivd.kit.edu/publications/2017/svgf/svgf_preprint.pdf), HPG 2017 (§ 4).
- NIST, [constante de Stefan-Boltzmann](https://physics.nist.gov/cgi-bin/cuu/Value?sigma).
- M. N. Polyanskiy, [base refractiveindex.info](https://github.com/polyanskiy/refractiveindex.info-database), fichiers N-BK7 (catalogue SCHOTT 2017), eau à 20 °C (Daimon et Masumura 2007), argent (Johnson et Christy 1972), et les tables du catalogue de matières. Les articles et les catalogues d'origine n'ont pas été ouverts.
- International Gem Society, [table des indices de pierres](https://www.gemsociety.org/article/table-refractive-index-double-refraction-gems) : émeraude 1,565 à 1,602, topaze 1,609 à 1,643, almandin 1,770 à 1,820, obsidienne 1,450 à 1,550 ; contrôle du quartz, du corindon, de la fluorite et de la calcite.

Sans source ouverte, contrôlés par les tests : visée directe du soleil, intersection avec un triangle (Möller et Trumbore, de mémoire), arc-en-ciel, prisme, lentille boule, tirage du corps noir, valeurs usuelles du N-BK7 (`n_d`, nombre d'Abbe) et de l'eau.
