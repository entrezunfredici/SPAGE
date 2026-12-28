# Corrosion atmosphérique

**Objectif.** Donner l'épaisseur que perdent l'acier et le zinc à l'air libre. Module : `crates/physics-chemistry/src/corrosion.rs` ; scène `rouille`. Décision : [ADR 0043](../../../design/adr/0043-mixtures-corrosion-and-alkali-blasts.md).

## Équations

- `4 Fe + 3 O₂ + 6 H₂O → 4 Fe(OH)₃`, la rouille fraîche : 1,91 kg par kilogramme de fer.
- **Profondeur par face** : `d = r t^b` jusqu'à 20 ans, puis droite de même pente. `t` en années ; `b` = 0,523 pour l'acier, 0,813 pour le zinc : la couche formée freine la suite.
- `r`, perte de la première année : milieu de la catégorie d'atmosphère.

| µm/an | C1 | C2 | C3 | C4 | C5 | CX |
| --- | --- | --- | --- | --- | --- | --- |
| Acier | ≤ 1,3 | 1,3 à 25 | 25 à 50 | 50 à 80 | 80 à 200 | 200 à 700 |
| Zinc | ≤ 0,1 | 0,1 à 0,7 | 0,7 à 2,1 | 2,1 à 4,2 | 4,2 à 8,4 | 8,4 à 25 |

**Acier plongé**, en mm perdus par face :

| Années | 5 | 25 | 50 | 75 | 100 |
| --- | --- | --- | --- | --- | --- |
| Eau douce (à la surface) | 0,15 | 0,55 | 0,90 | 1,15 | 1,40 |
| Mer | 0,25 | 0,90 | 1,75 | 2,60 | 3,50 |

Droites entre ces points, puis prolongées.

**Zinc plongé** : loi `d = r t^b` passant par les vitesses moyennes mesurées sur 4 puis 8 ans, vitesse constante ensuite : 13 puis 10 µm/an en eau douce (lac de Gatun), 20 puis 16 µm/an en mer (Panama).

## Hypothèses et limites

- Loi mesurée, pas un calcul de l'oxygène et de l'eau : ni piqûres, ni contact entre deux métaux.
- Zinc plongé : deux eaux tropicales seulement ; ailleurs, de deux fois moins à dix fois plus.
- Changer de milieu en cours de route ajoute la perte de la même année dans le nouveau milieu.
- Cuivre et aluminium absents : exposant non trouvé. L'inox est supposé intact.
- La masse perdue suit la surface de départ. À l'écran, la pièce rétrécit à forme égale au lieu de s'amincir ; une pièce fixée à d'autres perd sa masse dans le compte, mais garde sa forme et sa résistance jusqu'à disparaître.
- Seule la scène `rouille` corrode : ailleurs, le temps réel ne montrerait rien.

## Sources

- EN 1993-5, tableau 4.2, lu dans l'[extrait d'ArcelorMittal](https://sheetpiling.arcelormittal.com/durability).
- Porter (1994), zinc plongé, lu chez l'[American Galvanizers Association](https://galvanizeit.org/hot-dip-galvanizing/how-long-does-hdg-last/in-water/water-corrosion-data).
- ISO 9223:2012, tableau 2, lu dans l'extrait public.
- ISO 9224 : loi, exposants et exemple lus de seconde main, sur un site technique ; norme non consultée.
