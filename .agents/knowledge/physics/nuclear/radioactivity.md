# Radioactivité

Modules : crate `physics-radioactivity` ; `apps/sandbox/src/scene/radiation.rs`. Décision : [ADR 0055](../../../design/adr/0055-radioactivity-from-materials.md).

## Phénomène

Un noyau instable se désintègre : il émet un alpha, un électron (bêta) ou des photons (gamma, X), chauffe la matière qui les arrête, et laisse un descendant qui peut être instable à son tour.

## Équations

- Chaîne : `dNᵢ/dt = −λᵢ Nᵢ + Σⱼ b(j→i) λⱼ Nⱼ`, avec `λ = ln 2 / T` (s⁻¹), `T` la demi-vie (s), `b` la part de l'embranchement. Solution de Bateman.
- Activité : `A = Σ λᵢ Nᵢ` (Bq).
- Chaleur : `P = Σ λᵢ Nᵢ Ēᵢ` (W), `Ē` = énergie moyenne des alpha (recul du noyau compris), bêta, électrons et photons. Les neutrinos ne sont pas comptés.
- Dose dans l'air d'une source ponctuelle : `K̇ = Σ n E (μ_en/ρ)_air · B · exp(−Σ (μ/ρ) ρ x) / (4π r²)` (Gy/s), `n` photons par seconde d'énergie `E`, `x` longueur traversée dans chaque écran, `B ≥ 1` le facteur d'accumulation (photons diffusés qui arrivent quand même).

## Méthode numérique

`exp(A t)` par mise à l'échelle et carrés : tous les termes sont positifs ; après chaque carré, la diagonale `exp(−λ t)` et la somme de chaque colonne sont remises à leur valeur exacte. La formule analytique de Bateman se perd en différences entre des demi-vies de 0,16 µs et des milliards d'années.

Pour une pièce : 8 points par forme simple ; de chacun, la longueur traversée dans chaque pièce (pavé, boule, cylindre exacts ; capsule prise pour un cylindre ; autre forme : sa boîte). L'autoabsorption de la source en découle. Une mesure tous les 30 pas (0,25 s).

## Données

- Demi-vies, embranchements, raies : ENSDF et évaluations des états fondamentaux, servies par l'[API LiveChart de l'AIEA](https://nds.iaea.org/relnsd/vcharthtml/api_v0_guide.html), relevées le 30 décembre 2026. Table `data.rs` générée par programme (21 noyaux de départ et leurs descendants).
- `μ/ρ`, `μ_en/ρ` : [NIST SRD 126](https://physics.nist.gov/PhysRefData/XrayMassCoef/), éléments 1 à 92, air, eau, béton ordinaire, borosilicate. Portées : [NIST ESTAR et ASTAR](https://physics.nist.gov/PhysRefData/Star/Text/intro.html), air sec.
- Le générateur n'est pas versionné.
- `B` : calculé par notre propre tirage de photons (diffusion Compton de Klein-Nishina, 150 000 par point) pour huit matières, dix énergies et six épaisseurs en libres parcours (table `buildup.rs`, écrite par l'essai ignoré `write_buildup`). Il n'est pas comparé aux tables ANSI/ANS-6.4.3.

## Hypothèses et limites

- Désintégration moyenne : ni bruit de comptage, ni compteur Geiger.
- Rayonnement diffusé : `B` d'un écran uniforme de la matière la plus épaisse ; au-delà de 10 libres parcours, il est mal connu. Ni diffusion par le sol ni les côtés. Ce n'est pas un outil de radioprotection.
- Dose = kerma dans l'air des photons de plus de 10 keV. Ni alpha, ni bêta, ni rayonnement de freinage dans la dose. La dose du joueur (1 Gy de photons = 1 Sv) est cumulée et affichée avec ce qu'elle fera.
- Syndrome d'irradiation aiguë, à partir de 0,7 Sv : nausées, répit, maladie, puis guérison (sous 4 Sv) ou mort, avec le temps restant affiché ; le joueur ralentit pendant les nausées et la maladie. Plages des CDC (*Acute Radiation Syndrome: Information for Clinicians*) : moelle 0,7 à 10 Gy (nausées de 1 h à 2 jours, répit de 1 à 6 semaines), tube digestif 10 à 50 Gy (mort en 2 semaines), système nerveux au-delà (mort en 3 jours). La date retenue dans chaque plage, la durée de la maladie et le seuil de 4 Sv (LD50 de 2,5 à 5 Gy) sont des **choix**. Ce temps du corps suit l'accélération des scènes `radioactivite`, `reacteur` et `chicago` ; ailleurs il est réel. La dose, elle, s'accumule en temps réel. Une nouvelle dose ne relance pas la maladie depuis le début.
- Neutrons, fission, criticité et activation des pièces : [fiche](neutronics.md). La fission spontanée (californium 252, curium 248) est ignorée : sa chaleur manque, et les noyaux suivent la voie alpha.
- Branches sous 0,1 % et transition isomérique du protactinium 234m négligées. Le radon reste dans la pièce.
- Pièces supposées purifiées un mois avant d'être posées. Un morceau cassé repart de cet âge.
- Les pièces et l'eau des bassins font écran ; l'eau versée ne protège pas. La pierre et les minéraux sont pris pour du béton, le bois et les plastiques pour de l'eau, à leur masse volumique.
- La chaleur est accélérée comme les autres chaleurs des pièces ; une pièce radioactive ne fond pas.
- Dans la scène, le temps accéléré n'agit que sur la désintégration.
- Les sources sont vieillies et mesurées chacune son tour (une fois en 30 pas) ; au-delà de cinq fois sa taille, une pièce est prise pour un point. Avec 41 sources : 4 ms au pire par pas (release).

## Vérification

`cargo test -p physics-radioactivity` :

| Cas | Référence | Tolérance |
| --- | --- | --- |
| Décroissance d'une et deux demi-vies | `½`, `¼` | `1e-12` |
| Sr-90 → Y-90, d'une heure à 30 ans | Bateman à deux étages | `1e-10` |
| Uranium après 10 millions d'années | équilibre séculaire ; noyaux conservés | 2 % ; `1e-10` |
| 20 ans de thorium en 1 ou 200 pas | égalité | `1e-9` |
| Chaleur de Po-210, Am-241, Pu-239 | écart des masses atomiques | 1 % |
| Puissances massiques, constantes de kerma de Co-60 et Cs-137 | valeurs usuelles **rappelées de mémoire, non relues** | 3 % ; 2 % |

Aucune constante de kerma publiée n'a pu être lue (pages inaccessibles ou PDF illisibles ici).

Bac à sable (`radiation::tests`) : source d'essai de cobalt à 1 m, derrière 5 cm de plomb et 20 cm de béton ; longueurs traversées ; pièce de polonium qui s'échauffe.
