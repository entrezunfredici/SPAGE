# ADR 0026 — Frottement dans la résolution du solide déformable

- **Statut** — option 4 retenue par le responsable le 24 décembre 2026 ; phase 1 implémentée, cible à 10 % atteinte (98,6 à 98,9 % de `μ g`)
- **Date** — 24 décembre 2026

## Contexte

Le frottement de Coulomb du solide déformable est une correction de vitesse faite **après** la résolution du pas : elle retire au plus `μ J / m` à la vitesse relative d'un sommet ou d'un point de face, et le corps en contact reçoit l'impulsion `m δ` que ce sommet absorbe ([contact.rs](../../../crates/physics-deformable/src/contact.rs)). Sur un solide mou, la masse du sommet domine sa raideur et cela donne des résultats justes (plan incliné, bloc glissant au `μ g` à 5 %). Sur un solide **raide et retenu**, le sommet est tiré en arrière au pas suivant par ses voisins : la force transmise au corps tend vers `m_sommet v / h` au lieu de `μ N`.

Mesuré le 24 décembre 2026 (`probe_friction_vs_density`, ignorée) : pavé de 2000 kg à 1 m/s sur une colonne de `E = 1e10`, `μ = 0,3`, décélération `0,171 / 1,618 / 2,474 m/s²` pour `ρ = 1e3 / 1e4 / 1e5 kg/m³` (attendu `μ g = 2,94`). La chaleur du frottement ([`StepReport::friction_heat`](../../project/current-state.md)) suit la même erreur.

Un correctif local a été essayé puis annulé : borner par la masse implicite de Jacobi `m + h² K_ii` rend la décélération indépendante de la densité (`2,47 m/s²`) mais fait échouer `friction_slows_a_sliding_block_at_mu_g` (bloc libre : `0,889 m/s` au lieu de `0,411`), parce que la diagonale de `K` ignore les modes de translation rigide.

## Options examinées

1. **Ne rien changer** : documenter la limite (corps lourd sur solide raide et ancré). Aucun risque, mais la chaleur et le glissement y sont faux.
2. **Masse implicite de Jacobi** : essayée, annulée (voir ci-dessus).
3. **Force de Coulomb régularisée dans le résidu de Newton** : `F_t = −μ N φ(v_rel / ε)`, `N` pris au tour de contact précédent. Simple à brancher, mais le frottement collé devient un fluage de vitesse `~ε`, et la précision dépend du seuil `ε` et du pas. Une étude de 2022 (résumé lu) rapporte qu'un frottement **retardé** donne un collage inexact et dépendant du pas, ce qui va contre cette option si `N` est retardé.
4. **Opérateur de Delassus et projection sur le cône** : après la résolution sans frottement, calculer la réponse du solide à une impulsion tangente en chaque point de contact (`W = J A⁻¹ Jᵀ`, `A = mass_shift M + stiff_shift K` : la matrice du pas), résoudre le problème de Coulomb sur les impulsions (Gauss-Seidel projeté, ou la résolution par contact de Daviet et al.), puis mettre à jour les vitesses par une résolution linéaire. C'est l'esprit des « projections étagées » de Kaufman et al. (2008), appliquées aux solides déformables. Exact pour le collé comme pour le glissé, y compris la translation rigide.
5. **Frottement dans le même point fixe que le corps rigide** : le point fixe sur les vitesses des corps (`BODY_ITERATIONS`) itère déjà sur des impulsions ; y mettre la réponse du solide au frottement. Même calcul que l'option 4, mais à l'intérieur de la boucle des corps.

## Recommandation (non décidée)

L'option **4**, par phases :

- **Phase 1** : maillages à factorisation directe (`direct.rs`, tailles du bac à sable et des tests). Une résolution par point de frottement donne les colonnes de `W` (le code de `impulse_jacobian` applique déjà `A⁻¹` avec les sommets tenus). Prototype sur le cas de la colonne et sur le bloc libre ; comparaison au comportement actuel.
- **Phase 2** : gros maillages (gradient conjugué) : `W` sans matrice, une résolution linéaire par application ; coût à mesurer avant de décider.
- **Phase 3** : la chaleur du frottement se déduit du travail des impulsions (`J · v_rel moyen`), plus de formule en masse du sommet.

Le comportement actuel resterait celui des maillages sans factorisation tant que la phase 2 n'est pas faite.

## Critères d'acceptation

- Colonne raide ancrée, pavé lourd : décélération à `10 %` de `μ g` (test `a_heavy_box_on_a_stiff_anchored_column_slides_at_mu_g`, ignoré tant que le chantier n'est pas fait), **à toute densité de la colonne**.
- Non-régression : `friction_slows_a_sliding_block_at_mu_g` (5 %), le plan incliné de `rigid.rs` (tient sous l'angle de frottement, glisse au-dessus), les tests de conservation de la quantité de mouvement avec frottement, `the_friction_heat_equals_the_work_of_the_friction_force`.
- Collé : un bloc au repos sur un sol rugueux ne vibre pas (vitesse sous un seuil à fixer, mesuré avant).
- Coût : pas du bac à sable (mousse, 11,2 ms en release au 24 décembre) augmenté de moins de 20 % ; à décider avec le responsable.

## Sources (résumés de recherche lus, articles non lus en entier)

- D. M. Kaufman, S. Sueda, D. L. James, D. K. Pai, « Staggered Projections for Frictional Contact in Multibody Systems », *ACM Trans. Graph.* 27(5), SIGGRAPH Asia 2008, art. 164, [doi:10.1145/1409060.1409117](https://www.doi.org/10.1145/1409060.1409117).
- G. Daviet, F. Bertails-Descoubes, L. Boissieux, « A Hybrid Iterative Solver for Robustly Capturing Coulomb Friction in Hair Dynamics », *ACM Trans. Graph.* 30(6), SIGGRAPH Asia 2011, art. 139, [HAL hal-00647497](https://hal.archives-ouvertes.fr/hal-00647497).
- Frottement implicite et frottement retardé : [arXiv 2211.10618](https://arxiv.org/html/2211.10618v3) (résumé de recherche uniquement ; à lire avant de citer un chiffre).
- Méthodes de Newton non lisses pour corps déformables : [arXiv 1907.04587](https://arxiv.org/pdf/1907.04587) (résumé de recherche uniquement).

## Conséquences si l'option 4 est retenue

Le contact du solide déformable passe d'une correction par sommet à un petit problème d'impulsions couplées par le solide. Les modèles du corps rigide (`engine-core`) ne changent pas. Le test de non-régression `step_with_bodies` doit rester bit à bit identique quand le frottement est nul.

## Phase 1 : résultat (24 décembre 2026)

Implémentée dans `friction.rs` (`Solid::solve_friction`) et `solve.rs` (`Solid::compliance`, `friction_in_the_solve`) : opérateur de Delassus restreint aux contacts frottants, Gauss-Seidel projeté sur le disque `|J| ≤ μ J_n`, chaleur déduite du travail des impulsions.

- **Vitesses seulement.** Déplacer aussi les positions de `Δx` écartait le solide de l'équilibre du pas : un pavé au repos sur une colonne portait 204,5 N pour 196,2 N. En ne corrigeant que les vitesses, il porte 196,199 N (`a_resting_box_weighs_the_same_with_both_schemes`).
- **Aiguillage.** Le chemin n'est pris que si le maillage a une factorisation directe et si `h² max(K_ii/m_i)/c > 1` (`c = 1` en Euler implicite, `4` en trapèzes). Sinon, l'ancienne correction par sommet reste juste (la masse du sommet domine) et coûte moins : le bloc de mousse du bac à sable, forcé sur le nouveau chemin, passait de 10,7 à 113 ms par pas (7,3 résolutions par pas, 170 contacts, 5 à 10 ms chacune). Il reste à 12,2–13 ms avec l'aiguillage. Le seuil de 1 est un ordre de grandeur, non optimisé.
- **Résultat sur la colonne raide.** Décélération du pavé de 2000 kg sur 20 pas : `2,902 / 2,908 / 2,910 m/s²` pour `ρ = 1e3 / 1e4 / 1e5`, soit 98,6 à 98,9 % de `μ g = 2,943` (cible : 10 %). Ancien chemin sur le même scénario : `0,354 / 2,259 / 2,942` (juste seulement à `ρ = 1e5`). Test : `a_heavy_box_on_a_stiff_anchored_column_slides_at_mu_g`.
- **Un faux écart de 17 %.** Une première mesure sur 40 pas donnait 2,42 m/s² (82 %), « constant pas après pas ». L'impulsion de frottement appliquée valait pourtant exactement sa borne `μ J_n` (29,43 N·s par pas pour 98,1 N·s de poussée normale). Le défaut était dans le scénario : la colonne mesure 0,2 m et le pavé parcourt 0,2 m en 40 pas, son centre dépasse donc le bord vers le pas 20. Par tranches de 10 pas la décélération vaut 2,94, 2,48 puis 1,39 m/s². La mesure se fait maintenant sur 20 pas.
- **Non régression.** Les tests de frottement du contact, du plan incliné, de conservation de la quantité de mouvement et de chaleur du frottement passent ; la suite `cargo test --release --workspace --no-fail-fast` passe (44 suites).
- **Phases 2 et 3 :** non faites (gros maillages au gradient conjugué ; chaleur déjà déduite du travail des impulsions pour les maillages directs).

## Boîte sans frottement sur une colonne

Une boîte posée sans frottement (`μ = 0`) sur une colonne déformable finit par glisser et tomber (vers le pas 1000 à `h = 4 ms`, maillage de Kuhn) : sa vitesse latérale croît de façon exponentielle (1,8e-3, 4,3e-3, 1,6e-2, 5,3e-2 m/s aux pas 100, 200, 400, 600), le long de la diagonale `(−x, −y)`. Ce n'est pas un défaut du frottement : le décentrage incline la surface, le pavé glisse, et le décentrage augmente. La graine était la dérive latérale du maillage de Kuhn. Sur `TetMesh::symmetric_block`, la vitesse latérale au pas 50 est 160 fois plus faible (`4,8e-6` contre `7,7e-4 m/s`) et la boîte tient encore au pas 1000 (centre à `0,0967 / 0,0982` pour `0,1` au départ). La croissance exponentielle reste, ce qui est attendu : l'instabilité est physique et il subsiste une graine plus petite (échantillonnage des faces, intégration). Avec `μ = 0,5`, la boîte reste en place (sonde `probe_resting_box_settling`).

## Recul du corps rigide (29 décembre 2026)

Le frottement était résolu contre la vitesse **supposée** du corps dans le point fixe du couplage. Contre un solide raide, son sens s'inversait dès que cette vitesse franchissait celle du solide, et le point fixe sautait d'un côté à l'autre : le choc d'un bloc d'acier sur une barre d'acier échouait (`NotConverged("couplage rigide")`). C'est l'option 5, réduite à la part du corps rigide.

- La vitesse de départ d'un contact est celle que le corps aurait sans frottement, sous les poussées du passage. L'opérateur `W` reçoit en plus la réponse du corps, `J / m + (I⁻¹ (r × J)) × r'`. Au point fixe, les équations sont les mêmes qu'avant.
- Test : `a_steel_block_dropped_on_a_steel_bar_comes_to_rest_on_it`. Dans le balayage de 60 lancers de `a_brutal_impact_is_subdivided_instead_of_failing`, 1 lancer demande encore des demi-pas, au lieu de 7.
- Essayés et retirés, car inutiles une fois le recul pris en compte : dérivée exacte du frottement et pas de Newton raccourcis (1 095 passes au lieu de 1 493 sur ce cas).
