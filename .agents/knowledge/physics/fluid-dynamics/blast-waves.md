# Souffle d'une explosion

**Objectif.** Onde de choc dans l'air et poussée sur les pièces. Modules : `crates/physics-fluids/src/{blast,panels}.rs`, `Structures::press`, `apps/sandbox/src/scene/burst.rs` ([ADR 0038](../../../design/adr/0038-fire-explosions-and-chemistry.md)).

## Équations

Équations d'Euler d'un gaz parfait : masse, quantité de mouvement et énergie `E = P/(γ − 1) + ρu²/2` conservées, sans viscosité ni gravité ; `γ = 1,4`.

- Force sur une pièce : `−Σ (P − P₀) A n` sur des morceaux de sa surface.
- Explosion forte (Sedov) : front en `(E t² / α ρ)^(1/5)`.
- Souffle près de la charge (Díaz et Rigby) : `ΔP = 7E / (6 · 7,86 R³)`.

## Méthode

MUSCL-Hancock, limiteur minmod, flux HLLC ; nombre de Courant 0,8 sur la somme des vitesses des trois axes. Seule la zone que l'onde a atteinte est calculée. Un solide est une maille pleine qui réfléchit ; les bords sont des murs ou ouverts.

Dans le bac à sable : 250 g d'essence mêlés à juste assez d'air, brûlés d'un coup. La pression de départ est celle de l'équilibre chimique en vase clos ([réactions](../chemistry/reactions.md)). Mailles de 25 cm ; pression relevée toutes les 0,35 ms ; souffle suivi 25 ms. Une pièce plus mince qu'une maille ferme quand même une épaisseur de mailles : sans cela l'onde traversait un mur de 20 cm et le poussait autant des deux côtés, donc rien ne cassait (`burst.rs`, `obstruct`). Contrepartie : un vide de moins d'une maille entre deux pièces minces est bouché.

## Hypothèses et limites

- Le nuage brûle d'un coup : un vrai nuage à l'air libre brûle plus lentement et souffle bien moins. C'est un majorant.
- Le pic est émoussé par la grille : 17 % trop bas au plus entre 0,9 et 1,1 m de 1 kg de TNT, avec des mailles de 3 cm. Avec celles du jeu, ni le pic ni l'impulsion n'ont été comparés à une mesure.
- Le souffle ne pousse ni le joueur, ni les liquides ; il traverse les vitres des bassins.
- La boule de feu à l'écran est un dessin.

## Sources

- S. Díaz, S. E. Rigby (2022), [*Blast wave kinematics*](https://eprints.whiterose.ac.uk/189567/1/D%C3%ADaz-Rigby2022_Article_BlastWaveKinematicsTheoryExper.pdf) : loi de pression, énergie du TNT.
- Tube de Sod, réflexion d'un choc et constante de Sedov : solutions exactes classiques. Schéma HLLC et MUSCL-Hancock : écrits de mémoire, vérifiés par ces solutions.
