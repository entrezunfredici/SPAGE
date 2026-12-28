# Oxydoréduction, piles et métaux dans l'eau

**Objectif.** Équilibrer une réaction d'oxydoréduction, dire si elle est spontanée et quelle énergie elle libère, faire débiter ou recharger une pile, suivre un morceau de lithium ou de sodium sur l'eau. Module : `crates/physics-chemistry` (`oxidation.rs`, `compound.rs`, `redox.rs`, `cell.rs`, `alkali.rs`) ; scènes `pile` et `sodium` du bac à sable. Décision : [ADR 0042](../../../design/adr/0042-redox-from-formation-energies.md).

## Vocabulaire

- L'**oxydant** prend des électrons, le **réducteur** en donne. Un couple les relie : `oxydant + n e⁻ → réducteur`.
- Le **nombre d'oxydation** compte les électrons perdus par un atome : 0 dans un corps simple, +1 pour H, −2 pour O. L'élément restant équilibre la charge. Il se calcule aussi pour les gaz : du méthane au CO₂, le carbone passe de −4 à +4.

## Équations

`F = 96 485,332 C/mol` ; `R = 8,314 J/(mol·K)` ; concentrations `c` en mol/L.

- **Équilibrage** : l'élément échangé, puis O avec H₂O, H avec H⁺, la charge avec `n` électrons. En milieu basique, H⁺ devient `H₂O − OH⁻`.
- **Énergie** : `ΔG(T) = ΔH − T ΔS`, à partir des tables à 25 °C, `ΔH` et `ΔS` constants.
- **Potentiel standard** : `E° = −ΔG / (n F)`. Il n'est pas tabulé mais déduit.
- **Nernst** : `E = E° − (R T / n F) Σ νᵢ ln aᵢ`, avec `a = c` pour un corps dissous et 1 pour un solide, l'eau ou un gaz sous 1 bar.
- **Équilibre** : `ln K = n F E° / (R T)`.
- **Faraday** : la charge débitée `q` transforme `q / (n F)` moles.
- **Pile** : `I = E / (r + R)` sur une résistance `R`, `I = (E − U) / r` face à une tension imposée `U` ; `r` est la résistance interne. Si `U > E`, la pile se recharge.
- **Bilan** : travail donné + énergie perdue = baisse d'enthalpie libre ; chaleur cédée = baisse d'enthalpie − travail.

## Méthode numérique

La charge débitée est la seule inconnue. Elle est repérée depuis l'épuisement le plus proche : une concentration de `1e-37` mol/L, courante à l'équilibre, reste exacte. Runge-Kutta implicite d'ordre 2 stable à tout pas (SDIRK2), pas adapté ; chaque étape a une solution unique, trouvée par dichotomie. Un solide épuisé arrête le courant.

## Lithium et sodium sur l'eau

`2 M + 2 H₂O → 2 M⁺ + 2 OH⁻ + H₂`, 222,7 kJ par mole de lithium et 184,3 par mole de sodium.

- La bille recule de `v M / ρ` par seconde, `v` en mol/(m²·s).
- **Sodium** : `v = 3,55e6 exp(−33 260 / R T)`, ajusté sur les mesures d'Ashworth de 20 à 60 °C (4,7 à 24,6), à 12 % près.
- **Lithium** : `v = 310 (54,1 − 10 c) / F` à 25 °C, énergie d'activation 15,5 kcal/mol.
- **Goutte de lithium fondu** : 10 à 50 mol/(m²·s) sans explosion ; 30 retenu.
- **Explosion du sodium** : son délai n'est pas calculé. Aucune des billes de 1 g n'a explosé dans l'eau à 27 °C ou moins. Au-dessus, délai moyen `15,4 exp(−0,0425 (T − 10)) − 0,3` s, `T` en °C : courbe relevée sur la figure 2.26 de David, où les essais sont très dispersés. Pour un morceau plongé : `13,3 exp(−T / 41,6)` s, mesuré sur 2 g ; rien sous 15 °C.
- **Explosion du lithium** : seulement si le métal dépasse 400 °C et l'eau 30 °C. Le lithium froid n'explose pas.
- **Énergie du souffle** : 8 % de l'énergie chimique, le plus grand des rendements mesurés (0,01 à 8 %). Au plus 100 g par explosion : au-delà, les essais en montrent plusieurs. 100 g de sodium donnent 64 kJ.
- **Air humide** : la vapeur arrive à `k p / (R T)`, avec `k = 4,5 mm/s` (analogie de Lewis dans l'air calme) et `p` la pression de vapeur, tirée des tables. La surface ternit ; elle n'explose pas.

## Batteries

`Couple::with_ion` ajoute un ion au couple : le sulfate au plomb, le lithium entre deux solides.

- **Plomb** : `PbO₂ + 2 SO₄²⁻ + 4 H⁺ + Pb → 2 PbSO₄ + 2 H₂O`, 2,04 V.
- **Lithium-fer-phosphate** : `FePO₄ + LiC₆ → LiFePO₄ + C₆`, 3,32 V. Énergies comptées depuis les structures vides, à partir de deux paliers : 3,42 V et 0,10 V du lithium.

- **Usure du lithium-fer-phosphate** : `Q = A exp(−(31 700 − 370,3 C) / R T) · Ah^0,55` en %, `A = 31 630` et `C = 0,5` ; loi de Wang et al., mesurée de 15 à 60 °C sur des éléments de 2,2 Ah. Environ 6,6 % après 1 000 décharges à 25 °C. La batterie de la scène perd ces moles de solide.
- **Échauffement** : la chaleur de la pile chauffe ses deux bacs d'eau, refroidis par l'air (0,5 W/K, ordre de grandeur). La tension garde sa valeur à 25 °C.
- **Emballement** (`runaway.rs`) : quatre décompositions (film, borne négative, borne positive, électrolyte), chacune `dα/dt = A exp(−E / R T) f(α)`. L'élément 18650 s'emballe quand elles chauffent plus que le four ne refroidit. Au cobalt : sage à 145 °C (+6 K), emballé à 155 °C (+132 K). Au phosphate : +96 K à 218 °C.

## Hypothèses et limites

- Activité prise égale à la concentration : écart de quelques centièmes de volt dans une solution concentrée (ordre de grandeur de mémoire).
- Pas de retard des réactions aux électrodes (surtension), ni de transport des ions : une vraie pile s'affaiblit plus tôt.
- En recharge, l'eau peut se décomposer à la place du métal ; ce n'est pas calculé.
- Les ions du pont salin ne sont pas suivis. Les compartiments ne partagent pas leurs ions H⁺.
- **Batteries** : ions comptés à part de chaque côté ; acide sulfurique supposé tout à fait séparé en ions ; entropie négligée pour le lithium. Le palier du graphite, 0,10 V, est recoupé par un [extrait](https://escholarship.org/content/qt5052p64s/qt5052p64s.pdf).
- **Emballement** : ni court-circuit interne, ni combustion des gaz dans le bilan (la flamme est dessinée). Le phosphate chauffe un tiers trop peu (mesuré : environ 150 K). Bugryniec et al. impriment une épaisseur de film de 0,33 ; seule 0,033 rend leurs résultats. Masses par volume du modèle au cobalt : de mémoire.
- **Explosions** : la croûte d'hydroxyde, l'effet d'une eau au-dessus de 78 °C (explosions plus faibles) et la chaleur donnée à l'eau des bassins ne sont pas comptés. Le bassin n'arrête pas le souffle.
- **Souffle** : mailles de 12,5 cm. À 60 cm, une boîte de 20 cm reçoit 0,23 N·s vers l'extérieur ; avec des mailles de 9,4, 8,3 et 6,3 cm : 0,20, 0,12 et 0,36. La poussée n'est pas convergée : la croire à un facteur 2 près. Affiner coûte jusqu'à dix fois plus.
- **Lithium, valeur incertaine** : la loi vient d'une eau qui contient 3 à 5 mol/L de LiOH et elle est prolongée vers l'eau pure. Le métal est pris à la température de l'eau. Un gramme dure alors plus d'une heure à 20 °C. Une revue de l'US Navy donne 1,087 mol/(m²·min) à température ambiante, six fois moins vite encore (vue dans un extrait de recherche seulement).
- Au-delà de 60 °C, les vitesses gardent leur valeur à 60 °C.
- Flamme jaune, bille fondue et absence d'inflammation du lithium : observations publiées, reproduites par le dessin.
- Masse volumique du sodium liquide (927 kg/m³) : de mémoire. Lithium : 534 kg/m³, recoupé avec [Kiel](https://www.tf.uni-kiel.de/matwis/amat/iss/kap_1/basics/alkali.html) (530).

## Scènes

- **`pile`** : cinq piles, deux batteries, puis deux batteries dans un four de 100 à 310 °C (flèches gauche et droite) ; circuit ouvert, lampe de 10 Ω ou générateur de 0,2 à 4 V (haut et bas). Une heure par seconde. La couleur suit la concentration, l'épaisseur des plaques leur masse.
- **`sodium`** : 1 ou 100 g de sodium, 1 g de lithium, ou 100 g de lithium fondu à 450 °C, dans une eau de 5 à 60 °C ; des boîtes en carton de 60 g montrent le souffle. Le lithium est accéléré 60 fois, la bille d'un gramme grossie 12 fois. Un indicateur rosit avec les ions OH⁻.
- **Partout** : une pièce de `LITHIUM` ou de `SODIUM` réagit dans l'eau d'un bassin ou versée, et ternit à l'air (50 % d'humidité, choix). Elle explose si elle trempe ; un simple film d'eau ne suffit pas, faute d'essai publié. Le lithium n'y explose que chauffé au chalumeau.

## Vérification

`crates/physics-chemistry/tests/{redox,mixtures,fires}.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Oxydoréduction ».

## Sources

- D. D. Wagman et al., *The NBS tables of chemical thermodynamic properties* (1982), [version corrigée du NIST](https://doi.org/10.18434/M32124) : enthalpies et enthalpies libres, relevées dans le fichier CSV.
- [OpenStax, *Chemistry 2e*, annexe L](https://openstax.org/books/chemistry-2e/pages/l-standard-electrode-half-cell-potentials) : potentiels de comparaison.
- L. David, [*Sodium-water reaction: a heterogeneous runaway process*](https://theses.fr/2019AIXM0580), thèse, Aix-Marseille (2019) : délais, rendements et masses engagées ; tableau 2.2 des vitesses d'Ashworth (article d'origine non consulté).
- [*Corrosion of lithium in alkaline solution*](https://www.osti.gov/biblio/7253410) : loi de vitesse du lithium, lue dans le résumé seulement.
- [Lomperski et Corradini, 1993](https://www.ans.org/pubs/journals/fst/article-30170/) : gouttes de lithium fondu, lu dans le résumé seulement.
- [Batterie LFP et graphite](https://doi.org/10.1149/1945-7111/ac67b5) : tension d'environ 3,3 V, lue par extrait.
- Wang et al. (2011), loi d'usure, lue dans [Yuksel et al., 2017](https://www.cmu.edu/ceic/assets/docs/publications/published-papers/2017-and-2018/yuksel-et-al-2017.pdf), équation 29 et tableau 4.
- [Bugryniec et al., 2020](https://eprints.whiterose.ac.uk/161158/1/Parameter_Estimation_LFP_TR_model_V5.3.pdf) : décompositions du phosphate et essais au four.
- [Guide d'Altair](https://help.altair.com/hwcfdsolvers/acusolve/topics/acusolve/training_manual/thermal_runaway_user_guide_r.htm) : constantes du modèle du NREL, cobalt.
- Hatchard et al., essais au four du cobalt, cités par [Warwick](https://wrap.warwick.ac.uk/id/eprint/146838/1/WRAP-simplified-mathematical-model-heating-induced-thermal-batteries-2020.pdf) (extrait).
- G. Sivan, [*Chem 13 News*, septembre 2015](https://uwaterloo.ca/centre-advanced-science-education/news/sodium-and-potassium-reacting-water-absence-air) : dihydrogène recueilli.
- [Harvard, démonstration](https://sciencedemonstrations.fas.harvard.edu/presentations/reactions-li-na-and-k-water) (lue par extraits) : inflammation du sodium, pas du lithium.
- [Las Cruces Academy](https://lascrucesacademy.org/sodium-in-water-experiment-finale/) : durée d'une bille, essai scolaire sans protocole.
- Écrites de mémoire, puis vérifiées par les tests : loi de Nernst, bilans de la pile, SDIRK2.
