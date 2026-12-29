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
- **Arc** : quand un contact s'ouvre, le courant passe encore dans l'air sous `U = 13 + 1 200 d` volts, `d` étant l'écart en m. L'arc s'éteint sous 0,4 A, ou si la source ne fournit plus cette tension. Il allume ce qui brûle.
- **Corps humain** : 3 250 Ω sous 25 V, 1 050 Ω sous 1 000 V, 1 000 Ω mouillé. Le joueur est secoué dès 30 mA.

## Méthode numérique

- Potentiels des nœuds, un potentiel fixé par partie reliée, élimination du nœud le moins relié d'abord, sans soustraction.
- Contacts suivis de proche en proche depuis les batteries, seulement si une pièce qui conduit a bougé de 0,5 mm. Courants refaits 10 fois par seconde, avec les nouvelles températures.
- Chaque pièce est coupée en mailles, plus fines près de ses contacts (volumes finis).
- Inertie : pas implicite, une inconnue par boucle indépendante. Les pièces immobiles gardent leurs coefficients. Rien n'est calculé sans batterie, ni quand le courant ne change plus.
- `F` est la force calculée par le moteur de contact, sans le frottement, ou 5 kN pour un boulon ou un clou : choix.

## Hypothèses et limites

- Pas de condensateur. À l'ouverture d'une bobine, l'énergie part en une étincelle.
- Arc : tension indépendante du courant et du métal. Une seule batterie de 12 V n'en entretient pas.
- Self d'une bobine à noyau : le fer répond en droite ligne autour de son état. Saturé, il ne suit plus un courant qui monte. Quand le circuit s'ouvre, il rend son énergie jusqu'au coude de saturation.
- Large plaque : 16 % d'écart avec la théorie.
- Pas de couche d'oxyde sur les contacts, qui isolerait davantage.
- Isolent : bois, pierre, verre, plastique, colle, mortier, sol.
- Résistivité constante, faute de mesure à chaud, pour la fonte, le bronze, le titane et les alliages d'aluminium. Métal sans mesure : 50·10⁻⁸ Ω·m, et l'écran dit « ESTIMEE ».
- Batterie détruite quand son acide bout (108 °C, de mémoire).
- La chaleur des pièces va 30 fois plus vite qu'en vrai (réglable), pas la batterie, qui bouillirait en quelques secondes. Le sel se dissout aussi plus vite.

## Vérification

`crates/physics-electromagnetism/tests/circuits.rs` et les essais de `scene/circuit.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Circuits électriques ».

## Sources

- Résistivités : [Matula, 1979](https://srd.nist.gov/jpcrdreprint/1.555614.pdf), cuivre et argent ; [Desai et al., 1984](https://srd.nist.gov/jpcrdreprint/1.555725.pdf), aluminium ; [Desai et al., 1984](https://srd.nist.gov/jpcrdreprint/1.555723.pdf), zinc et tungstène ; [CINDAS, rapport 60](https://ia800104.us.archive.org/28/items/DTIC_ADA129078/DTIC_ADA129078.pdf), fer et nickel ; [CINDAS, aciers inoxydables](https://archive.org/details/DTIC_ADA129160), AISI 304.
- Autres métaux : *CRC Handbook*, relevé sur [Wikipédia](https://en.wikipedia.org/wiki/Electrical_resistivities_of_the_elements_(data_page)). Alliages : [Engineering ToolBox](https://www.engineeringtoolbox.com/resistivity-conductivity-d_418.html) et des tables lues par extraits.
- Contact : [Greenwood, 1966](https://inspectapedia.com/electric/Electrical_Contact_Greenwood_1966.pdf), qui rappelle `ρ / 2a`. Relation de Kohlrausch : [arXiv cond-mat/0311453](https://arxiv.org/pdf/cond-mat/0311453), lu par extrait. `H ≈ 3 Y` : [Hutchings](https://www.smf.phy.cam.ac.uk/system/files/documents/HutchingsTabor2009.pdf), extrait ; `Y` est la limite élastique, remplacée ici par la résistance à la traction. Tensions de fusion de Holm : de mémoire.
- Batterie : [EPA, SAE 2017-01-1211](https://19january2021snapshot.epa.gov/sites/static/files/2017-06/documents/sae-2017-01-1211-modeling-validation-of-12v-lead-acid-battery-for-stop-start-technology.pdf), chaleur massique. Les 5 mΩ sont un ordre de grandeur : 3 à 20 mΩ selon des sources lues par extraits.
- Fusion des corps purs : [températures](https://en.wikipedia.org/wiki/Melting_points_of_the_elements_(data_page)) et [chaleurs](https://en.wikipedia.org/wiki/Heats_of_fusion_of_the_elements_(data_page)) ; alliages : plages de [meltvalue](https://meltvalue.com/melting-points-of-metals.md) et [OnlineMetals](https://www.onlinemetals.com/en/melting-points), sauf le 2014 et les chaleurs de fusion, de mémoire.
- Tension de la batterie : [brevet US7429436](https://patents.google.com/patent/US7429436), lu par extrait ; règle « 0,84 + densité » confirmée par un cours d'EnerSys, lu par extrait.
- Arc : [10 à 15 V et 0,4 à 1 A au moins](https://www.scribd.com/doc/60075062/Arc-Suppression), et [environ 12 V par cm](https://www.scribd.com/document/482323965/ammerman2010-pdf) (Ammerman et al., 2010), lus par extraits. Les 13 V du cuivre : de mémoire.
- [Résistance du corps](https://en.wikipedia.org/wiki/Electrical_injury) ; [conductivité de l'eau](https://www.lenntech.com/applications/ultrapure/conductivity/water-conductivity.htm). Perception du courant continu : 2,1 à 12,6 mA selon les personnes ([NASA](https://ntrs.nasa.gov/api/citations/19730001338/downloads/19730001338.pdf)). Seuil de 30 mA : de mémoire.
- Self d'une barre droite : Ruehli, 1972, non consulté ; formule de mémoire, vérifiée par un essai. Bronze huilé : résistivité estimée d'après ses pores.
