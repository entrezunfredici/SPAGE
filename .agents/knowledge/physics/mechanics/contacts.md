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
- **Premier contact** pendant un déplacement : racine du second degré pour deux sphères ; exact contre un plan ; sinon avancée conservative. Si l'un des corps tourne, avancée conservative avec rotation : on avance de `d / (max(0, -n·Δx) + |ω_A| ρ_A h + |ω_B| ρ_B h)`, `Δx` le déplacement relatif sur le reste du pas, `ρ` la plus grande distance d'un point au centre (rayon d'une sphère, coin le plus éloigné de la boîte de la pièce sinon : un demi-côté de cube la sous-estime de `√3`) ; cette borne ne dépasse jamais le premier contact (Mirtich 1996). Une paire dont `|Δx| + (|ω_A| ρ_A + |ω_B| ρ_B) h` ne dépasse pas le seuil d'un appui n'est pas examinée : aucun de ses points ne peut approcher plus vite.

## Ordre d'un pas

1. **Appuis.** Un contact est « au repos » si le rapprochement des centres ne dépasse pas `4 Δv`. Tous les points sont résolus ensemble (Gauss-Seidel projeté accéléré par un gradient conjugué non lisse, voir plus bas ; démarrage à chaud). Un point qui se précipite par la seule rotation rebondit ici. Les points à portée de rotation sont pris avec le demi-côté de la pièce, pas la distance du coin : cette marge ne fait que partager les contacts avec le balayage, qui voit les autres ; avec le coin, à 150 itérations, les tas créaient plus d'énergie (`1,3 J` contre `0,5 J` sur 24 graines). Un corps n'est **tenu** que si les appuis changent sa vitesse de plus de `10⁻³ Δv` (rotation comprise, `|Δω| ρ`) : sa position devient alors `x₀ + v h`. En dessous, l'impulsion est négligée et l'état de l'intégrateur gardé : `x₀ + v h` est d'ordre un et retirait `½ m g² h²` par pas, avec Verlet, à des corps qui volent ensemble (colonne élastique).
2. **Chocs.** Translations et rotations sont balayées : entre deux chocs, chaque corps avance à vitesse constante et tourne à vitesse angulaire constante. Le choc le plus proche est traité en premier, avec la vitesse **à l'instant du choc** et les orientations de cet instant. Un rapprochement est un choc si sa **vitesse** dépasse celle d'un appui (`4 Δv`), même atteint tard dans le pas. Deux pièces déjà au contact sont un choc tout de suite si un point proche approche plus vite qu'un appui, rotation comprise. Le choc retient tous les points que le mouvement atteint avant la fin du pas (`d ≤ approche × temps restant`), avec rebond ; les autres points proches ferment leur écart sans le dépasser. Un événement sans impulsion (la rotation éloigne le point) est ignoré. Après un choc, le déplacement suit toujours la vitesse : il n'est plus rogné le long de la normale (ce rognage laissait le corps plus haut que sa vitesse, `+0,17 J` mesuré sur un cube qui pivote sur son coin). La paire qui vient de se choquer est reprédite avec le seuil d'un appui : la rotation peut ramener un autre point, mais un rapprochement aussi lent qu'un appui (la gravité du reste du pas) est laissé à l'étape suivante. Les paires que les appuis ont laissées parce qu'elles approchaient trop vite sont suivies jusqu'au bout : pour elles, tout rapprochement est un choc. Un corps arrêté (32 chocs) ne tourne plus jusqu'à la fin du pas : sa rotation sur place relançait des chocs sans fin contre ses voisins arrêtés. Un corps dont un choc a changé la rotation garde l'orientation suivie morceau par morceau, au lieu d'être tourné sur tout le pas à sa vitesse finale.
3. **Contacts après les chocs** (`settle`, Guendelman, Bridson et Fedkiw 2003, section 8 : la résolution des contacts suit celle des chocs et porte sur toutes les paires qui se recouvriraient à la position prédite). Pour les corps qui ont subi un choc et ceux des paires laissées par les appuis, chaque point qui se recouvrirait **en fin de pas** voit son approche réduite juste assez pour finir au contact, jamais au-delà (cible `v_n - d_fin / τ`, plafonnée à `0`, `τ` la durée restante après le dernier choc) ; la position de fin suit la nouvelle vitesse sur `τ`. Un point plus rapide qu'un appui est un choc que le balayage n'a pas vu (la rotation l'a ramené) : il finit au contact, puis son approche est entièrement arrêtée et la part élastique rendue (même précision que les chocs). Ce rebond ne déplace pas le corps : son instant n'est pas connu, il est pris en fin de pas ; placé plus tôt, il finirait le corps trop haut et créerait de l'énergie. Les impulsions sont calculées à l'orientation de fin, avec l'inertie et la vitesse angulaire ramenées à cette orientation à moment cinétique égal ; l'orientation de fin n'est pas modifiée (tournée en plus à vitesse constante, un corps non sphérique changeait d'énergie de rotation : `1,9e-4` de l'énergie d'un choc élastique à `100 m/s`). Sans cette étape, la gravité du reste du pas enfonçait d'environ `g h²` les corps sortis d'un choc, que la correction des recouvrements ressortait en créant de l'énergie.
4. **Groupes serrés.** Au-delà de 32 chocs dans un pas, le corps et ceux qu'il a touchés sont résolus d'un bloc, sans rebond. Un blocage qui dure repart des impulsions du pas précédent (démarrage à chaud). Gauss-Seidel, accéléré de même, ne parcourt que les contacts **utiles** (qui poussent ou sont violés, réexaminés tous les 5 passages ; la direction conjuguée repart de zéro quand cet ensemble change), de proche en proche depuis le décor fixe, et s'arrête quand, sur tous les contacts, ni l'approche en trop ni la séparation en trop d'un contact qui pousse ne dépassent `10⁻⁴` fois la plus grande vitesse, au plus après 4000 passages.
5. **Rotation** de chaque corps ([fiche](rotation.md)), sauf ceux dont le balayage a suivi la rotation.
6. **Recouvrements** restants : écartés en translation seule, pour ne pas changer l'énergie de rotation.
7. **Bilan d'énergie**, pour les corps qui viennent de **rebondir** : `ΔE = Δ(énergie cinétique) - Σ F·(x - x_libre)` doit être négatif ou nul, avec `x_libre = x₀ + (v₀ + v₁) h / 2`. L'excès est retiré des vitesses. Il ne s'applique **pas** aux appuis ni aux basculements : appliqué partout, il retirait la vitesse donnée par la gravité et **figeait des corps en plein déséquilibre** (bug corrigé le 28 novembre 2026).

## Gradient conjugué non lisse

Chaque passage de Gauss-Seidel projeté, toujours dans le même ordre, donne le résidu `r = λ_après − λ_avant` des impulsions (normale et frottement). Avec `β = ‖r‖² / ‖r_précédent‖²` (Fletcher-Reeves), on ajoute `β p` aux impulsions et aux vitesses des corps, puis `p ← β p + r` ; si `β > 1`, `p` repart de zéro. Pas entier, sans recherche linéaire. Trois écarts à l'article : (1) `β` est calculé **par groupe** de contacts reliés par des corps mobiles, pour qu'un groupe donne les mêmes bits seul ou dans la scène ; (2) après le pas ajouté, la poussée est ramenée à `≥ 0` et le frottement dans le **cône** : l'article raisonne sur des bornes en boîte, affines en `λ`, ce que le cône n'est pas, et sans projection un choc contre une pile endormie transmettait `7 %` de quantité de mouvement en moins ; (3) le sens des passages ne s'alterne plus : avec l'alternance, le gain disparaît (`tas-60`, 150 passages : 76,5 pas non convergés par graine avec Gauss-Seidel, 70 avec l'alternance, 3,8 sans). Pile de 12 corps, 300 passages : erreur de vitesse `0,42 → 8e-4 m/s` (sans frottement), `0,42 → 2,6e-3` (avec) ; piles frottantes à 4000 passages : `9,1e-3 → 1e-14 m/s`. Source : M. Silcowitz-Hansen, S. Niebe, K. Erleben, « A nonsmooth nonlinear conjugate gradient method for interactive contact force problems », *The Visual Computer* 26 (2010) 893–901, DOI 10.1007/s00371-010-0502-6, section 4 (lu en entier le 17 décembre 2026). Les auteurs n'observent pas de gain sur les grandes configurations (section 6) ; ici les tas et les tours en profitent (voir l'[état actuel](../../../project/current-state.md)).

## Hautes piles : résolution exacte

Gauss-Seidel converge lentement pour les modes globaux (une tour qui bascule ou cisaille d'un bloc). Quand il stagne, `refine` résout exactement, toutes les 64 passes et **groupe par groupe** (contacts sans corps mobile commun ; au plus 800 inconnues par groupe, 400 si la scène entière en compte plus de 800), le système `A Δ = b` (`A = J M⁻¹ Jᵀ`, régularisée à `1e-9`) des contacts qui poussent : inconnues = poussée normale et, pour ceux qui adhèrent (`|F_t| < 0,999 μ F_n`), deux impulsions tangentes ; équations = vitesse normale à la cible et glissement nul. Méthode d'**ensemble actif** : on avance jusqu'à la première borne (`F_n = 0` : contact gelé ; cône atteint : contact glissant), puis on résout de nouveau. La factorisation de Cholesky du premier tour est gardée : les inconnues retirées ensuite sont imposées nulles par un complément de Schur ; une inconnue qui revient, ou des retraits plus coûteux qu'une factorisation, font refactoriser. Gauss-Seidel reprend ensuite. Sources : Silcowitz-Abel, Niebe, Erleben, « Interactive rigid body dynamics using a projected Gauss-Seidel subspace minimization method », 2010 (idée : Gauss-Seidel trouve l'ensemble actif, une résolution directe en affine les valeurs ; à vérifier dans l'article) ; Nocedal et Wright, *Numerical Optimization*, ch. 16 (méthodes d'ensemble actif).

## Précision des groupes serrés

Mesuré sur 12 blocages capturés (en moyenne 700 contacts, 15 % utiles), contre 4000 passages complets, erreurs rapportées à la plus grande vitesse : pire approche en trop `5.5e-4` (identique), moyenne quadratique `6.3e-5` au lieu de `7.1e-5`, séparation en trop `1.0e-3` au lieu de `9.4e-4`, énergie égale à `0.004 %`, temps `21 ms` au lieu de `340`. Les résultats ne sont **pas** identiques au bit près.

## Coût, sans effet sur les résultats

- Taille et boîte de chaque pièce calculées une fois par résolution.
- Pas de frottement calculé pour un contact sans poussée ni frottement acquis, ni d'écart pour deux boîtes disjointes lors de la correction des recouvrements.
- L'écart entre deux pièces demandé de nouveau avec les mêmes formes aux **mêmes bits** de position est relu en mémoire (sauf contre un plan ou entre sphères, moins coûteux à recalculer). Les formes sont supposées immuables.
- Les groupes de contacts sans corps mobile commun sont répartis sur les cœurs quand la résolution est longue. Pour les appuis, après 64 passes communes, chaque groupe est mené seul à la tolérance (depuis le 15 décembre 2026 ; auparavant tous continuaient jusqu'à ce que le dernier converge) : un groupe ne dépend plus des autres (test `a_group_is_solved_as_if_it_were_alone`), et le résultat est le même au bit près quel que soit le nombre de cœurs.
- Les écarts entre paires (appuis, groupes serrés, chaque tour de correction des recouvrements) et les premières prédictions de chocs sont calculés sur plusieurs cœurs. Une pièce déplacée entre-temps change de position, donc est recalculée : résultat identique au bit près quel que soit le nombre de threads (`RAYON_NUM_THREADS`).
- À l'intérieur d'un seul groupe de contacts, la résolution reste **sur un cœur** : chaque impulsion dépend des précédentes.

## Choix propres au projet

- `e` d'une paire = le plus petit des deux.
- Le seuil `4 Δv`, la limite de 32 chocs, les groupes serrés et la correction en translation seule ne viennent pas des sources. Avec un seuil `2 Δv`, une boîte posée entretenait indéfiniment des micro-rebonds.
- Tolérances proportionnelles à la taille des pièces.

## Hypothèses et limites

- Un seul coefficient de frottement : pas de distinction statique et dynamique, ni de résistance au roulement ou au pivotement.
- Entre deux chocs, la rotation suivie par le balayage est à vitesse angulaire constante : exacte pour une inertie isotrope, d'ordre un sinon (précession négligée sur le morceau de pas).
- La correction des recouvrements soulève un corps sans retirer sa vitesse : tout recouvrement laissé par la résolution devient de l'énergie créée. Mesuré le 16 décembre 2026 sur un cube incliné lâché à `1 m/s` depuis 40 hauteurs : `185 J` créés avant les corrections des chocs, `0` à `h = 1/120` après ; à `h = 1/480`, hausses de `0,032 J` au pire pendant le basculement.
- Colonne élastique qui culbute : énergie finale `0,986`, `0,997` et `0,963` de celle du départ à `h = 0,01`, `0,005` et `0,001 s` (seuils du test `0,90`, `0,90` et `0,96` ; jamais plus de `1,01`).
- Un objet posé le centre exactement sur une arête est en équilibre théorique : il met quelques secondes à basculer, ou reste.
- Sans frottement, une pile glisse lentement : le moindre bruit l'incline.
- Un groupe serré non convergé qui repart du pas précédent n'offre pas de garantie sur l'énergie (aucune hausse sur les cas mesurés ; le bilan ne porte que sur les rebonds).
- Hautes piles avec frottement et tas denses : convergence lente et **coûteuse** (voir [l'état actuel](../../../project/current-state.md)), signalée par `unconverged_steps`. Mesuré le 5 décembre 2026 sur une tour de cubes de `10 kg`, `μ = 0.5`, `h = 1/120 s` : 7 cubes tiennent (`15 ms/pas`), 8 sont limites (`30 ms`), 9 et 10 ne convergent plus en 4000 passages. À 40 000 passages la tour de 10 est immobile à `2e-7 m`, mais à `189 ms/pas` : le résidu décroît régulièrement (facteur `0.985` par 250 passages), il ne cycle pas. Sans frottement, la même tour converge sans effort (`1.7 ms/pas`) ; une sur-relaxation de la seule impulsion normale (`ω = 1.3` à `1.9`) aggrave le bruit. La cause probable est le couplage entre les impulsions de frottement aux quatre coins et la rotation des cubes ; un frottement porté par le centre du contact, ou un solveur accéléré (gradient projeté de Mazhar et al.), reste à essayer.
- Loin de l'origine, la précision de `f64` limitera les contacts.

## Cas de référence

Les valeurs et seuils sont dans les [cas de référence](../../../validation/reference-cases.md).

**Module** — `engine-core` : `shape.rs`, `geometry.rs`, `manifold.rs`, `solver.rs`, `contact.rs`, `memo.rs`, `balance.rs`. Implémenté. Le bilan d'énergie est un choix du projet, sans source consultée.

## Sources

Consultées le 27 novembre 2026.

- D. Baraff, *Rigid Body Simulation II*, cours SIGGRAPH 1997 : impulsion avec rotation, éq. 8-18 ([PDF](https://www.cs.cmu.edu/~baraff/sigcourse/notesd2.pdf)).
- E. Catto, *Fast and Simple Physics using Sequential Impulses*, GDC 2006 : impulsions cumulées et conservées d'un pas au suivant, frottement borné par `μ P_n` ([PDF](https://box2d.org/files/ErinCatto_SequentialImpulses_GDC2006.pdf)).
- E. Catto, *Solver2D* ([article](https://box2d.org/posts/2024/02/solver2d/)) ; Jolt Physics, architecture, lue en partie en résumé ([documentation](https://jrouwe.github.io/JoltPhysics/)).
- dyn4j : [GJK](https://dyn4j.org/2010/04/gjk-distance-closest-points/) et [EPA](https://dyn4j.org/2010/05/epa-expanding-polytope-algorithm/).
- R. Sedgewick, K. Wayne, *Event-Driven Simulation* ([page](https://algs4.cs.princeton.edu/61event/index.php)).
- B. Mirtich, *Impulse-based Dynamic Simulation of Rigid Body Systems*, thèse, UC Berkeley, décembre 1996 : avancée conservative avec borne sur la vitesse angulaire, **connue par des sources secondaires** (thèse non lue, consultées le 16 décembre 2026) : E. Drumwright, *True Rigidity: Interpenetration-free Multi-Body Simulation with Polytopic Contact*, Toyota Research Institute ([arXiv 1608.02171](https://arxiv.org/pdf/1608.02171)), qui en donne la borne et rappelle qu'elle tombe à zéro en contact permanent ; [archive SIGGRAPH](https://history.siggraph.org/?p=118268).

- E. Guendelman, R. Bridson, R. Fedkiw, « Nonconvex Rigid Bodies with Stacking », *ACM Transactions on Graphics* 22(3), SIGGRAPH 2003, p. 871-878 ([PDF](http://physbam.stanford.edu/papers/stanford2003-01.pdf), lu le 18 décembre 2026) : section 5, ordre chocs, vitesses, contacts, positions ; section 8, contacts à restitution nulle sur les positions prédites, y compris pour les objets encore en choc (étape 3).

Méthodes voisines, **connues par des résumés de recherche** (articles non lus) : propagation de choc, des contacts résolus par couches depuis le bas (même article, section 8.2, non reprise ici) ; gradient projeté accéléré (Mazhar et al. 2015) ; répartition de masse pour le calcul parallèle (Tonge et al. 2012, [DOI](https://dx.doi.org/10.1145/2185520.2185601)). Le choix des contacts utiles et le critère d'arrêt sont propres au projet.

La restitution de Poisson est appliquée sans source consultée ; elle est validée par les bilans d'énergie des tests.
