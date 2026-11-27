# Contacts avec rotation et frottement

**Objectif.** Faire se heurter, s'appuyer, glisser et rouler des corps de formes quelconques.

## Équations et unités

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `n` | Normale unitaire de B vers A | sans unité |
| `d` | Écart signé en un point, négatif en cas de recouvrement | m |
| `r_A`, `r_B` | Bras de levier depuis chaque centre de masse | m |
| `v_rel = v_A + ω_A×r_A - v_B - ω_B×r_B` | Vitesse relative au point | m/s |
| `e` | Coefficient de restitution, de 0 à 1 | sans unité |
| `μ` | Coefficient de frottement | sans unité |
| `P_n`, `P_t` | Impulsions normale et tangentielle | N·s |
| `Δv` | Vitesse ajoutée par les forces pendant le pas | m/s |
| `h` | Pas de temps | s |

Une impulsion `P` en un point donne `v_A += P/m_A` et `ω_A += I_A⁻¹ (r_A × P)`, l'opposé pour B. La masse comprend la masse ajoutée. La réponse selon une direction `u` est `1/m_A + 1/m_B + (r_A×u)·I_A⁻¹(r_A×u) + (r_B×u)·I_B⁻¹(r_B×u)`.

- **Normale** : `P_n ≥ 0` cumulée, pour atteindre la vitesse visée.
- **Frottement de Coulomb** : adhérence si l'impulsion qui annule le glissement vérifie `|P_t| ≤ μ P_n` ; sinon impulsion `μ P_n` **opposée au glissement**. `μ` d'une paire = `√(μ_A μ_B)`.
- **Rebond de Poisson** : compression jusqu'à arrêter le rapprochement, puis on rend `e` fois l'impulsion de compression. Pour un point, c'est `v⁺ = -e v⁻`.

## Formes

Une forme convexe est décrite par sa fonction support, éventuellement arrondie, et par sa **face, arête ou sommet** le plus avancé dans une direction. Une forme creuse est un assemblage de pièces convexes. Un plan infini est un corps fixe.

- **Écart et normale** : GJK quand les cœurs sont séparés, EPA quand ils se recouvrent ; point support contre un plan.
- **Points de contact** : un point pour un sommet, les points les plus proches pour deux arêtes croisées, sinon la face la plus riche découpe l'autre.
- **Premier contact** pendant un déplacement : racine du second degré pour deux sphères ; exact contre un plan ; sinon avancée conservative.

## Ordre d'un pas

1. **Appuis.** Un contact est « au repos » si le rapprochement des centres ne dépasse pas `4 Δv`. Tous les points sont résolus ensemble (Gauss-Seidel projeté, sens alterné, démarrage à chaud). Un point qui se précipite par la seule rotation rebondit ici.
2. **Chocs.** Les translations sont balayées, orientations figées. Le choc le plus proche est traité en premier, avec la vitesse **à l'instant du choc**. Un événement sans impulsion (la rotation éloigne le point) est ignoré.
3. **Groupes serrés.** Au-delà de 32 chocs dans un pas, le corps et ceux qu'il a touchés sont résolus d'un bloc, sans rebond.
4. **Rotation** de chaque corps ([fiche](rotation.md)).
5. **Recouvrements** restants : écartés en translation seule, pour ne pas changer l'énergie de rotation.
6. **Bilan d'énergie**, pour les corps qui viennent de **rebondir** : `ΔE = Δ(énergie cinétique) - Σ F·(x - x_libre)` doit être négatif ou nul, avec `x_libre = x₀ + (v₀ + v₁) h / 2`. L'excès est retiré des vitesses. Il ne s'applique **pas** aux appuis ni aux basculements : appliqué partout, il retirait la vitesse donnée par la gravité et **figeait des corps en plein déséquilibre** (bug corrigé le 28 novembre 2026).

## Choix propres au projet

- `e` d'une paire = le plus petit des deux.
- Le seuil `4 Δv`, la limite de 32 chocs, les groupes serrés et la correction en translation seule ne viennent pas des sources. Avec un seuil `2 Δv`, une boîte posée entretenait indéfiniment des micro-rebonds.
- Tolérances proportionnelles à la taille des pièces.

## Hypothèses et limites

- Un seul coefficient de frottement : pas de distinction statique et dynamique, ni de résistance au roulement ou au pivotement.
- La détection continue ne couvre que la **translation** : un corps allongé qui tourne très vite peut traverser un obstacle.
- La correction des recouvrements peut encore ajouter un peu d'énergie : colonne élastique qui culbute, `0.36 %` au pic à `h = 1 ms`.
- Un objet posé le centre exactement sur une arête est en équilibre théorique : il met quelques secondes à basculer, ou reste.
- Sans frottement, une pile glisse lentement : le moindre bruit l'incline.
- Hautes piles avec frottement et tas denses : convergence lente et **coûteuse** (voir [l'état actuel](../../../project/current-state.md)), signalée par `unconverged_steps`.
- Loin de l'origine, la précision de `f64` limitera les contacts.

## Cas de référence

Les valeurs et seuils sont dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `engine-core` : `shape.rs`, `geometry.rs`, `manifold.rs`, `solver.rs`, `contact.rs`, `balance.rs`. Implémenté. Le bilan d'énergie est un choix du projet, sans source consultée.

## Sources

Consultées le 27 novembre 2026.

- D. Baraff, *Rigid Body Simulation II*, cours SIGGRAPH 1997 : impulsion avec rotation, éq. 8-18 ([PDF](https://www.cs.cmu.edu/~baraff/sigcourse/notesd2.pdf)).
- E. Catto, *Fast and Simple Physics using Sequential Impulses*, GDC 2006 : impulsions cumulées, frottement borné par `μ P_n` ([PDF](https://box2d.org/files/ErinCatto_SequentialImpulses_GDC2006.pdf)).
- E. Catto, *Solver2D* ([article](https://box2d.org/posts/2024/02/solver2d/)) ; Jolt Physics, architecture, lue en partie en résumé ([documentation](https://jrouwe.github.io/JoltPhysics/)).
- dyn4j : [GJK](https://dyn4j.org/2010/04/gjk-distance-closest-points/) et [EPA](https://dyn4j.org/2010/05/epa-expanding-polytope-algorithm/).
- R. Sedgewick, K. Wayne, *Event-Driven Simulation* ([page](https://algs4.cs.princeton.edu/61event/index.php)).

La restitution de Poisson est appliquée sans source consultée ; elle est validée par les bilans d'énergie des tests.
