# Circuits électriques

**Objectif.** Calculer le courant continu dans des pièces de métal qui se touchent, et la chaleur qu'il y laisse. Module : `crates/physics-electromagnetism` ; bac à sable : `apps/sandbox/src/scene/circuit.rs`, scène `circuit`. Décision : [ADR 0047](../../../design/adr/0047-current-through-touching-parts.md).

## Équations

- **Nœuds** : la somme des courants est nulle (Kirchhoff). **Branche** : `I = (V₁ − V₂ + E) / R` (Ohm). `E` : tension de la source, en V.
- **Conducteur** : `div(σ grad V) = 0` dans son volume, `σ = 1/ρ(T)`. Résistivité `ρ` en Ω·m. Pour une barre, `R = ρ L / S`.
- **Impuretés** : elles ajoutent une résistivité constante (Matthiessen). Acier : fer pur + 4,7·10⁻⁸ Ω·m.
- **Contact** : le courant s'étrangle dans une tache de rayon `a = √(F / (π H))`, d'où `R = (ρ₁ + ρ₂) / (4a)` (Holm). `F` : force ; `H` : dureté du plus tendre, prise à 3 fois sa résistance à la traction (Tabor).
- **Contact trop chargé** : il fond, s'élargit et reste soudé. Sa tension ne dépasse pas `U = 2 √(L₀ (T_f² − T²))`, avec `L₀` = 2,443·10⁻⁸ V²/K² : 0,41 V pour le cuivre.
- **Chaleur** : `R I²`. À sa température de fusion, une pièce garde cette température jusqu'à avoir reçu sa chaleur de fusion, puis elle disparaît et coupe le circuit.
- **Chaleur entre pièces** : elle passe par la même tache que le courant, de conductance `L₀ T / R` (Wiedemann et Franz).
- **Batterie au plomb** : `E = 6 (0,84 + d)`, `d` étant la densité de l'acide, soit 12,72 V pleine et 11,76 V vide ; 5 mΩ, 70 A·h et 1 080 J/(kg·K) pour 25 × 17 × 20 cm. Une autre taille suit la longueur et la section. Refroidie par l'air, 10 W/(m²·K).
- **Eau** : 0,05 S/m au robinet, bien plus avec du `SEL GEMME` dissous. Il faut 1,23 V pour la décomposer.
- **Inertie du courant** : la tension d'une boucle vaut `U = R I + dΦ/dt` (Faraday). `Φ` : flux magnétique, en Wb, celui de tous les courants voisins (Neumann) et du fer qu'ils aimantent. C'est ce qui fait la self, le transformateur et l'étincelle.
- **Arc** : quand un contact s'ouvre, le courant passe encore dans l'air sous `U = U₀ + 1 200 d` volts, `d` étant l'écart en m. `U₀` dépend des métaux : 13 V pour le cuivre, 14 V pour l'acier, 10,5 V pour le zinc, et la moyenne entre deux métaux. L'arc s'éteint sous 0,1 à 1 A selon le métal, ou si la source ne fournit plus cette tension. Il allume ce qui brûle.
- **Corps humain** : 3 250 Ω sous 25 V, 1 050 Ω sous 1 000 V, 1 000 Ω mouillé. Le joueur est secoué dès 30 mA ; danger mortel dès 90 mA.

## Méthode numérique

- Potentiels des nœuds, un potentiel fixé par partie reliée, élimination du nœud le moins relié d'abord, sans soustraction.
- Contacts suivis de proche en proche depuis les batteries, seulement si une pièce qui conduit a bougé de 0,5 mm. Courants refaits 10 fois par seconde, avec les nouvelles températures.
- Chaque pièce est coupée en mailles, plus fines près de ses contacts (volumes finis).
- Inertie : pas implicite, une inconnue par boucle indépendante. Les pièces immobiles gardent leurs coefficients. Rien n'est calculé sans batterie, ni quand le courant ne change plus.
- `F` est la force calculée par le moteur de contact, sans le frottement, ou 5 kN pour un boulon ou un clou : choix.

## Hypothèses et limites

- Pas de condensateur : une feuille de plastique de 1 m² et 0,1 mm entre deux plaques ne garderait que 14 µJ sous 12 V. À l'ouverture d'une bobine, l'énergie part en une étincelle.
- Arc : tension indépendante du courant. Une seule batterie de 12 V n'en entretient qu'entre deux pièces de zinc ou d'argent, et à peine.
- Self d'une bobine à noyau : le fer répond en droite ligne autour de son état. Saturé, il ne suit plus un courant qui monte. Quand le circuit s'ouvre, il rend son énergie jusqu'au coude de saturation.
- La réponse discrète du fer n'est pas réciproque (écarts d'environ 11 % entre `M_pq` et `M_qp` sur la scène `bobine`) : la matrice prend leur moyenne, car une inductance mutuelle est symétrique. C'est une correction choisie, pas une réponse réciproque : la cause (champ pris aux centres des blocs, potentiel vu comme un dipôle) reste. Sur `bobine`, courant et chaleur bougent de moins de 0,1 %. Le flux du fer avant et après le pas passe par cette même matrice : calculés autrement, des courants constants induisaient une tension.
- Large plaque : 16 % d'écart avec la théorie.
- Rouille de l'acier et du zinc (scène `rouille`) : un simple contact est coupé si elle est trop épaisse pour la tension des batteries, à 10⁷ V/m. Un boulon, un clou ou une soudure la traverse. Les films minces des autres métaux, percés dès une fraction de volt, sont ignorés.
- Isolent : bois, pierre, verre, plastique, colle, mortier, sol.
- Résistivité constante, faute de mesure à chaud, pour la fonte, le bronze, le titane et les alliages d'aluminium. Métal sans mesure : 50·10⁻⁸ Ω·m, et l'écran dit « ESTIMEE ».
- Batterie détruite quand son acide bout (114 °C).
- La chaleur des pièces va 30 fois plus vite qu'en vrai (réglable), pas la batterie, qui bouillirait en quelques secondes. Le sel se dissout aussi plus vite.

## Vérification

`crates/physics-electromagnetism/tests/circuits.rs` et les essais de `scene/circuit.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Circuits électriques ».

## Sources

- Résistivités : [Matula, 1979](https://srd.nist.gov/jpcrdreprint/1.555614.pdf), cuivre et argent ; [Desai et al., 1984](https://srd.nist.gov/jpcrdreprint/1.555725.pdf), aluminium ; [Desai et al., 1984](https://srd.nist.gov/jpcrdreprint/1.555723.pdf), zinc et tungstène ; [CINDAS, rapport 60](https://ia800104.us.archive.org/28/items/DTIC_ADA129078/DTIC_ADA129078.pdf), fer et nickel ; [CINDAS, aciers inoxydables](https://archive.org/details/DTIC_ADA129160), AISI 304.
- Autres métaux : *CRC Handbook*, relevé sur [Wikipédia](https://en.wikipedia.org/wiki/Electrical_resistivities_of_the_elements_(data_page)). Alliages : [Engineering ToolBox](https://www.engineeringtoolbox.com/resistivity-conductivity-d_418.html) et des tables lues par extraits.
- Contact : [Greenwood, 1966](https://inspectapedia.com/electric/Electrical_Contact_Greenwood_1966.pdf), qui rappelle `ρ / 2a`. Relation de Kohlrausch : [arXiv cond-mat/0311453](https://arxiv.org/pdf/cond-mat/0311453), lu par extrait. `H ≈ 3 Y` : [Hutchings](https://www.smf.phy.cam.ac.uk/system/files/documents/HutchingsTabor2009.pdf), extrait ; `Y` est la limite élastique, remplacée ici par la résistance à la traction. Tensions de fusion de Holm : de mémoire.
- Batterie : [EPA, SAE 2017-01-1211](https://19january2021snapshot.epa.gov/sites/static/files/2017-06/documents/sae-2017-01-1211-modeling-validation-of-12v-lead-acid-battery-for-stop-start-technology.pdf), chaleur massique. Les 5 mΩ sont un ordre de grandeur : 3 à 20 mΩ selon des sources lues par extraits.
- Fusion des corps purs : [températures](https://en.wikipedia.org/wiki/Melting_points_of_the_elements_(data_page)) et [chaleurs](https://en.wikipedia.org/wiki/Heats_of_fusion_of_the_elements_(data_page)) ; alliages : plages de [meltvalue](https://meltvalue.com/melting-points-of-metals.md) et [OnlineMetals](https://www.onlinemetals.com/en/melting-points) ; alu 2014 : [MakeItFrom](https://www.makeitfrom.com/material-properties/2014-AlCu4SiMg-3.1255-A92014-Aluminum), lu par extrait. Chaleurs de fusion du laiton et de la fonte : [LibreTexts](https://chem.libretexts.org/Ancillary_Materials/Reference/Reference_Tables/Bulk_Properties/B3%3A_Heats_of_Fusion_%28Reference_Table%29) ; du titane : [Engineering ToolBox](https://www.engineeringtoolbox.com/fusion-heat-metals-d_1266.html) ; inox 304, 6061 et bronze à l'étain C90700 : MakeItFrom ([304](https://www.makeitfrom.com/material-properties/AISI-304-S30400-Stainless-Steel), [6061](https://www.makeitfrom.com/compare/6061-AlMg1SiCu-3.3214-H20-A96061-Aluminum/AISI-304-S30400-Stainless-Steel), [bronze](https://www.makeitfrom.com/material-properties/UNS-C90700-SAE-65-Gear-Bronze)), lus par extraits. Ébullition de l'acide à 37 % : [Alliance Chemical](https://docs.alliancechemical.com/tds/sulfuric-acid-37-battery-acid).
- Tension de la batterie : [brevet US7429436](https://patents.google.com/patent/US7429436), lu par extrait ; règle « 0,84 + densité » confirmée par un cours d'EnerSys, lu par extrait.
- Arc : [10 à 15 V et 0,4 à 1 A au moins](https://www.scribd.com/doc/60075062/Arc-Suppression), et [environ 12 V par cm](https://www.scribd.com/document/482323965/ammerman2010-pdf) (Ammerman et al., 2010), lus par extraits. Cuivre : 13,1 V mesurés ([dlib.si](https://dlib.si/stream/URN:NBN:SI:DOC-REVQXM3M/7b126859-33de-44de-aa07-30b3015e0ea1/TEXT)). Or : [brevet US 7129434](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7129434). Argent, or et platine : [manuel Ney, table 1-3](https://deringerney.com/wp-content/uploads/2022/04/Ney-Contact-Manual-Revised-1st-Edition.pdf) ; nickel : 14 V (table de Holm, lue par extrait) ; fer, tungstène, zinc et molybdène : Holm, de mémoire. Champ qui perce un oxyde : [brevet US 7319339](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7319339).
- [Résistance du corps](https://en.wikipedia.org/wiki/Electrical_injury) ; [conductivité de l'eau](https://www.lenntech.com/applications/ultrapure/conductivity/water-conductivity.htm). Perception du courant continu : 2,1 à 12,6 mA selon les personnes ([NASA](https://ntrs.nasa.gov/api/citations/19730001338/downloads/19730001338.pdf)). Fibrillation en courant continu : 90 à 130 mA (même page sur les blessures électriques). Seuil de 30 mA : celui des [disjoncteurs différentiels](https://en.wikipedia.org/wiki/Residual-current_device), fixé pour le courant alternatif.
- Self d'une barre droite : Ruehli, 1972, non consulté ; formule de mémoire, vérifiée par un essai. Bronze huilé : résistivité estimée d'après ses pores.
