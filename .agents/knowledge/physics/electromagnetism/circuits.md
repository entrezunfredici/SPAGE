# Circuits électriques

**Objectif.** Calculer le courant continu dans des pièces de métal qui se touchent, et la chaleur qu'il y laisse. Module : `crates/physics-electromagnetism` ; bac à sable : `apps/sandbox/src/scene/circuit.rs`, scène `circuit`. Décision : [ADR 0047](../../../design/adr/0047-current-through-touching-parts.md).

## Équations

- **Nœuds** : la somme des courants est nulle (Kirchhoff). **Branche** : `I = (V₁ − V₂ + E) / R` (Ohm). `E` : tension de la source, en V.
- **Barre** : `R = ρ(T) L / S`. Résistivité `ρ` en Ω·m, longueur `L`, section `S`.
- **Impuretés** : elles ajoutent une résistivité constante (Matthiessen). Acier : fer pur + 4,7·10⁻⁸ Ω·m.
- **Contact** : le courant s'étrangle dans une tache de rayon `a = √(F / (π H))`, d'où `R = (ρ₁ + ρ₂) / (4a)` (Holm). `F` : force ; `H` : dureté du plus tendre, prise à 3 fois sa résistance à la traction (Tabor).
- **Contact trop chargé** : il fond, s'élargit et reste soudé. Sa tension ne dépasse pas `U = 2 √(L₀ (T_f² − T²))`, avec `L₀` = 2,443·10⁻⁸ V²/K² : 0,41 V pour le cuivre.
- **Chaleur** : `R I²`. À sa température de fusion, une pièce garde cette température jusqu'à avoir reçu sa chaleur de fusion, puis elle disparaît et coupe le circuit.
- **Batterie au plomb** : 6 × 2,04 V, le potentiel normal calculé en [oxydoréduction](../chemistry/redox.md) ; 5 mΩ, 70 A·h et 1 080 J/(kg·K) pour 25 × 17 × 20 cm. Une autre taille suit la longueur et la section.

## Méthode numérique

- Potentiels des nœuds, un potentiel fixé par partie reliée, matrice symétrique résolue par Cholesky.
- Contacts suivis de proche en proche depuis les batteries, seulement si une pièce qui conduit a bougé de 0,5 mm. Courants refaits 10 fois par seconde, avec les nouvelles températures.
- Chaque pièce est une barre droite le long de son plus grand côté ; ses contacts y sont des points.

## Hypothèses et limites

- Courant continu établi : ni bobine, ni condensateur, ni courant alternatif.
- Une pièce large et courte n'est pas une barre : sa résistance est approchée. Deux contacts face à face, au travers d'une pièce, sont comptés sans résistance.
- `F` est le poids de la pièce la plus légère, ou 5 kN pour un boulon ou un clou : choix. Pas de couche d'oxyde, qui isolerait davantage.
- Isolent : bois, pierre, verre, plastique, colle, mortier, sol. L'eau aussi, ce qui est faux pour une eau salée. Le joueur ne risque rien.
- Résistivité constante, faute de mesure à chaud, pour la fonte, le bronze, le titane et les alliages d'aluminium. Métal sans mesure : 50·10⁻⁸ Ω·m, et l'écran dit « ESTIMEE ».
- Batterie : tension fixe jusqu'à la dernière goutte ; aucun refroidissement ; détruite quand son acide bout (108 °C, de mémoire).
- La chaleur des pièces va 30 fois plus vite qu'en vrai (réglable), pas la batterie.
- Une pièce chauffée ne chauffe pas celles qu'elle touche.

## Vérification

`crates/physics-electromagnetism/tests/circuits.rs` et les essais de `scene/circuit.rs` ; chiffres dans les [cas de référence](../../../validation/reference-cases.md), « Circuits électriques ».

## Sources

- Résistivités : [Matula, 1979](https://srd.nist.gov/jpcrdreprint/1.555614.pdf), cuivre et argent ; [Desai et al., 1984](https://srd.nist.gov/jpcrdreprint/1.555725.pdf), aluminium ; [Desai et al., 1984](https://srd.nist.gov/jpcrdreprint/1.555723.pdf), zinc et tungstène ; [CINDAS, rapport 60](https://ia800104.us.archive.org/28/items/DTIC_ADA129078/DTIC_ADA129078.pdf), fer et nickel ; [CINDAS, aciers inoxydables](https://archive.org/details/DTIC_ADA129160), AISI 304.
- Autres métaux : *CRC Handbook*, relevé sur [Wikipédia](https://en.wikipedia.org/wiki/Electrical_resistivities_of_the_elements_(data_page)). Alliages : [Engineering ToolBox](https://www.engineeringtoolbox.com/resistivity-conductivity-d_418.html) et des tables lues par extraits.
- Contact : [Greenwood, 1966](https://inspectapedia.com/electric/Electrical_Contact_Greenwood_1966.pdf), qui rappelle `ρ / 2a`. Relation de Kohlrausch, dureté de Tabor et tensions de fusion de Holm : de mémoire.
- Batterie : [EPA, SAE 2017-01-1211](https://19january2021snapshot.epa.gov/sites/static/files/2017-06/documents/sae-2017-01-1211-modeling-validation-of-12v-lead-acid-battery-for-stop-start-technology.pdf), chaleur massique. Les 5 mΩ sont un ordre de grandeur : 3 à 20 mΩ selon des sources lues par extraits.
- Températures et chaleurs de fusion : manuels, de mémoire.
