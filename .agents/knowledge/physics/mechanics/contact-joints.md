# Liaisons mécaniques par contacts

**Objectif.** Pivots, glissières, bielles, engrenages et cames faits seulement de pièces qui se touchent, sans liaison ajoutée au solveur. Les [rotules](joints.md) restent disponibles dans le moteur, sans jeu ni frottement.

## Les liaisons

| Liaison | Pièces | Ce qui la tient |
| --- | --- | --- |
| Pivot | Axe rond dans un trou percé, écrou au bout | Contacts sur le tour du trou, jeu `j` sur le diamètre |
| Glissière | Bloc entre des rails | Faces opposées |
| Bielle-manivelle | Deux pivots et une glissière | `x = r cos a + √(l² − r² sin² a)` |
| Engrenage | Dents `n₁` et `n₂` au même pas | Dent contre dent : `ω₂ = −ω₁ n₁ / n₂` en moyenne |
| Came | Disque percé à `e` de son centre, poussoir plat | Course `2 e` |
| Levier | Pivot, bras `a₁` et `a₂` | `m₁ a₁ = m₂ a₂` à l'équilibre |

**Clapet commandé.** Une came de rayon `R`, centrée à `e` de l'axe, soulève un poussoir plat à la hauteur `e cos(ψ − ψ₀) + R`. Une tige raccourcie de `e (1 − cos γ)` par rapport à la levée pleine n'ouvre le clapet que pour `|ψ − ψ₀| < γ`, avec une levée de `e (1 − cos γ)` au plus. `ψ₀` cale l'ouverture sur la course, `γ` fixe sa durée. Déduit de la géométrie du disque, sans autre source.

Le trou rond est un octogone autour du cylindre : l'axe y tourne sans forcer. Un cylindre plein de rayon `r` posé dans son trou freine à `α = 2 µ g / r` (rad/s²).

## Frottement

Le frottement est celui de chaque **pièce**, plus celui du corps entier : un axe en bronze soudé à une roue d'acier garde le sien. Entre deux pièces, moyenne géométrique `µ = √(µ₁ µ₂)`, une règle de calcul et non une loi physique.

| Contact | `µ` |
| --- | --- |
| Acier sur acier | 0,5 |
| Bronze huilé sur acier | 0,07 |
| PTFE sur acier | 0,05 |

## Moteur

Couple `C ≤ 400 N·m` et vitesse au plus 4 rad/s, autour de l'axe du trou ou de la pièce. Il monte à plein couple en 1 s, s'appuie sur le monde (rien ne reçoit la réaction) et ne freine jamais.

## Limites

- **Porte-à-faux.** Une bielle devant un panneau, tenue d'un seul côté, penche, ralentit le calcul et finit par casser. La tenir des deux côtés.
- **Jeu.** 1 mm sur le diamètre. D'avant en arrière, au-delà de quelques millimètres, les pièces penchent et se coincent.
- **Anneau mince.** Il faut quelques centimètres de matière autour d'un trou : sous un choc, l'axe peut traverser un anneau mince.
- Un coulisseau horizontal chargé repose sur son rail avec 0,05 mm de recouvrement que le calcul tente sans cesse de corriger : plusieurs fois plus lent qu'à la verticale.
- Dents droites et plates : le rapport est exact en moyenne, pas à chaque instant.
- Pas d'usure, d'échauffement ni de film d'huile.

## Cas de référence

[Liaisons par contacts](../../../validation/reference-cases.md#liaisons-par-contacts).

## Sources

Bronze fritté huilé (SAE 841), densité et résistance à la compression : [National Bronze](https://nationalbronze.com/sae-841-bronze-bearings.php). Frottement du PTFE : [Polymers 2020, 12, 155](https://www.mdpi.com/2073-4360/12/1/155), lu par son résumé. Écrits de mémoire : traction, module et frottement du bronze huilé, moyenne géométrique, relations de la bielle, de l'engrenage et de la came (géométrie élémentaire).

## Code

`apps/sandbox/src/scene/drive.rs` (trous, moteurs, scènes `moteur` et `mecanismes`), `crates/engine-core/src/shape.rs` (`Shape::friction`), `crates/physics-structures/src/material.rs` (`BRONZE HUILE`). Implémenté.
