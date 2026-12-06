# Solides déformables — éléments finis en tétraèdres (jalon M0)

**Statut :** étude (M0). Rien n'est implémenté. Décision de principe : [ADR 0013](../../../design/adr/0013-transformable-matter.md) (SimulMax = réalisme maximal ; Optimix = temps réel, modèles légers à voir).

## Phénomène et objectif

Un solide se déforme sous charge, élastiquement (il revient), puis plastiquement (déformation permanente) avant de rompre. On veut des déformations **finies** (rotations et flexions importantes), pas seulement petites.

## Équations (source : Sifakis et Barbič, *FEM Simulation of 3D Deformable Solids*, cours SIGGRAPH 2012, partie 1, lue le 6 décembre 2026)

Symboles : `X` position au repos, `x` position déformée, `F = ∂x/∂X` gradient de déformation, `Ψ(F)` densité d'énergie élastique (J/m³), `P = ∂Ψ/∂F` premier tenseur de Piola-Kirchhoff (Pa), `μ, λ` coefficients de Lamé, `E` module de Young, `ν` coefficient de Poisson, `R` rotation de la décomposition polaire `F = R S`, `J = det F`.

- Lamé : `μ = E / (2 (1 + ν))`, `λ = E ν / ((1 + ν)(1 − 2ν))` (§3.2).
- **Élasticité linéaire** (petites déformations) : `Ψ = μ ε:ε + (λ/2) tr²(ε)`, `ε = ½ (F + Fᵀ) − I` ; fiable pour de petits mouvements seulement (§3.2).
- **Linéaire corotationnelle** (§3.4) : `Ψ(F) = μ ‖F − R‖²_F + (λ/2) tr²(RᵀF − I)` ; `P(F) = 2 μ (F − R) + λ tr(RᵀF − I) R`. Imite l'élasticité linéaire dans le repère tourné de l'élément ; la décomposition polaire s'ajoute au coût.
- **Néo-hookéen** (§3.6) : `Ψ = (μ/2)(I₁ − 3) − μ log J + (λ/2) log² J` ; `P = μ (F − F⁻ᵀ) + λ log(J) F⁻ᵀ`. Barrière d'énergie infinie quand `J → 0` ; mais `J < 0` (élément inversé) rend énergie et contrainte indéfinies : les notes conseillent de remplacer temporairement `F` par le plus proche `F̃` avec `det F̃ > 0`.
- Remarque des notes : un `λ` grand dans les modèles linéaires ne force pas `J = 1` (seulement `div u = 0`) ; seul le néo-hookéen contrôle le vrai changement de volume.

## Discrétisation par tétraèdres linéaires (§4)

- Sommets au repos `Y₁…Y₄`, déformés `x₁…x₄`. `D_m = [Y₁−Y₄, Y₂−Y₄, Y₃−Y₄]` (constante), `D_s = [x₁−x₄, x₂−x₄, x₃−x₄]`, `F = D_s D_m⁻¹` (constant dans l'élément).
- Volume au repos `W = |det D_m| / 6`.
- Forces nodales : `H = −W P(F) D_m⁻ᵀ`, colonnes = forces des nœuds 1 à 3 ; `f₄ = −f₁ − f₂ − f₃`.

## Intégration en temps (§4.4)

**Euler implicite** (stable pour des pas bien plus grands que l'explicite, mais **dissipatif** : il amortit les vibrations ; mesuré, voir les cas de référence). Pour conserver l'énergie d'une vibration élastique, la crate offre aussi la **règle des trapèzes** (Newmark `β = 1/4`, `γ = 1/2`, ordre 2). `x_{n+1} = x_n + h v_{n+1}`, `v_{n+1} = v_n + h M⁻¹ f(x_{n+1}, v_{n+1})`. Newton modifié : à chaque itération, résoudre

`( (1 + β/h) K(x) + M/h² ) Δx = (1/h) M (v_n − v) + f_e(x) + f_d(x, v)`,

où `K = −∂f/∂x` (symétrique, définie positive), `f_d = −β K v` l'amortissement de Rayleigh, puis `v ← v + Δx/h`. Résolution par gradient conjugué, sans assembler `K`. Avec `h → ∞` : problème **quasi statique** `K Δx = f` (utile pour la flèche d'une poutre à l'équilibre).

## Chaleur (M1, étape 3)

**Équations** (lois classiques, **non relues dans une source pendant cette étude** : à vérifier dans un ouvrage de transfert thermique ou d'éléments finis, par exemple Incropera ou Bathe) :

- Conduction (loi de Fourier) : `ρ c ∂T/∂t = ∇·(k ∇T) + q`, avec `k` conductivité (W/m/K), `c` chaleur massique (J/kg/K), `q` puissance volumique (W/m³).
- Éléments linéaires : capacité concentrée `C_i = Σ ρ c W / 4`, conductance d'élément `k W G Gᵀ` (`G` : gradients des fonctions de forme, lignes de `D_m⁻¹`), Euler implicite `(C/h + K_T) T' = (C/h) T + q`, résolu par gradient conjugué ; bord sans condition = **isolé** (condition naturelle).
- Dilatation thermique libre : `F = F_e (s I)`, `s = 1 + α (T̄ − T_ref)` par élément (`T̄` : moyenne des quatre sommets). Énergie `s³ W Ψ(F/s)`, première contrainte de Piola `s² P(F/s)`, rigidité `s · dP`. À `T = T_ref` on retrouve le modèle isotherme.

**Hypothèses et limites** : couplage **à sens unique** (la température dilate le solide ; la chaleur due à la déformation, effet thermoélastique, et celle du frottement sont négligées) ; propriétés indépendantes de la température (l'ADR 0013 prévoit qu'elles en dépendent avant la fusion : à faire) ; dilatation linéaire en `ΔT` (valable pour `α ΔT ≪ 1`) ; un seul matériau par solide ; pas de rayonnement ni de convection aux bords.

## Hypothèses et limites

- Éléments linéaires : déformation constante par tétraèdre ; le **verrouillage** (`ν` proche de 0,5, flexion avec peu d'éléments) n'est **pas traité dans les notes lues** : à étudier avant de valider la flexion.
- Le corotationnel ne contrôle pas le vrai changement de volume ; il peut produire une rigidité fausse en compression extrême (notes §3.4).
- Plasticité (von Mises, écrouissage) et rupture : non lues en entier, voir ci-dessous.

## Choix proposé pour M1 (à confirmer)

1. Modèle de départ : **corotationnel linéaire** (cohérent avec la flèche analytique des petites déformations ; les rotations finies sont tenues), énergie et forces comme ci-dessus. Néo-hookéen ensuite, pour la compression extrême.
2. Euler implicite + gradient conjugué ; explicite pour référence de convergence (pas borné par `h ≲ L / √(E/ρ)`, ADR 0013).
3. Une crate dédiée (`physics-deformable`) créée **seulement** au début de M1, sans rendu ni dépendance vers le bac à sable.
4. Chaleur : champ de température couplé (dilatation) après la mécanique, comme demandé par l'ADR 0013.

## Cas de référence proposés (critères de sortie de M1)

À vérifier dans des ouvrages de résistance des matériaux (Timoshenko ; Rao, *Mechanical Vibrations*) : ces formules sont classiques mais **n'ont pas été relues dans cette étude**.

| Cas | Référence analytique | Critère |
| --- | --- | --- |
| Barre en traction | `δ = F L / (E A)`, contraction latérale `−ν ε` | écart relatif ≤ `1e-6` (champ homogène exact pour des tétraèdres linéaires) |
| Poutre en porte-à-faux, statique | `δ = F L³ / (3 E I)` (Euler-Bernoulli, `L/h ≥ 10`) | converge vers la référence quand le maillage s'affine ; écart ≤ quelques % à maillage fixé, documenté |
| Poutre, vibration libre | `ω₁ = (1,875)² √(E I / (ρ A L⁴))` | période à quelques % ; énergie conservée sans amortissement |
| Rotation rigide | un corps tourné sans déformation | énergie élastique nulle (test de rotation du modèle corotationnel) |
| Conservation | masse, quantité de mouvement, moment cinétique | à la tolérance du solveur |
| Convergence | maillage et pas de temps | ordre mesuré |

## Müller et Gross 2004 (lu en entier le 6 décembre 2026)

M. Müller, M. Gross, « Interactive Virtual Materials », Graphics Interface 2004 ([PDF](https://matthias-research.github.io/pages/publications/GI2004.pdf)).

- **Élasticité** : tétraèdres linéaires, loi de Hooke, matrice de rigidité d'élément `K_e = V_e B_eᵀ E B_e` précalculée. **Rigidité « warped » par élément** : `f_e = R_e K_e (R_e⁻¹ x − x₀)`, avec `R_e` la rotation de l'élément (décomposition polaire de la transformation affine des coordonnées barycentriques, §2.4). Les forces d'un élément somment à zéro (pas de forces fantômes) et un mouvement rigide ne produit aucune force. C'est le **même modèle que le corotationnel linéaire** de Sifakis et Barbič, retenu pour M1.
- **Intégration** : Euler implicite, système linéaire par gradient conjugué à nombre d'itérations fixé ; pas de `0,01 s`. Le coût de la somme des matrices tournées est petit devant la résolution.
- **Plasticité** (§3) : déformation plastique `ε_plastique` par élément, `ε_élastique = ε_totale − ε_plastique` ; si `‖ε_élastique‖₂ > c_yield`, `ε_plastique += h c_creep ε_élastique` ; plafonnée à `c_max`. **Critère sur la norme de la déformation**, pas un von Mises en contrainte : c'est un modèle d'animation, pas un modèle de matériau mesuré. Reprise de O'Brien et al. 2002 (non lu).
- **Rupture** (§4) : on coupe à la contrainte principale maximale `σ_max` au-delà d'un seuil, en fendant un sommet le long d'un plan perpendiculaire à la direction de `σ_max`. La fissure suit les faces des tétraèdres, donc dépend du maillage (les auteurs le signalent).
- **Conclusion** : méthode conçue pour le **temps réel** (stabilité inconditionnelle, plausibilité visuelle). Elle convient à **Optimix**. Pour **SimulMax**, l'élasticité corotationnelle peut servir de base, mais la plasticité et la rupture doivent venir d'un modèle de matériau validé (voir ci-dessous).

## Plasticité et rupture pour SimulMax (M2, à fixer)

- Plasticité : critère de von Mises (limite d'élasticité `σ_y`), écoulement associé, écrouissage ; intégration par **retour radial** (return mapping). Sources à lire : J. C. Simo, T. J. R. Hughes, *Computational Inelasticity*, Springer 1998 (ouvrage non consulté) ; O'Brien, Bargteil, Hodgins, ACM TOG 21(3), 2002 (PDF non téléchargeable depuis l'hébergeur de [CMU](https://ri.cmu.edu/publications/graphical-modeling-and-animation-of-ductile-fracture) ; résumé seul lu : von Mises, écrouissage cinématique simple, limite d'élasticité finie).
- Référence de validation : essai de traction uniaxial, courbe contrainte-déformation bilinéaire (module tangent `E_t`), décharge élastique de pente `E`, déformation plastique résiduelle `ε_p = ε − σ/E`.
- Rupture : critère à fixer ; remaillage à l'amorçage d'une fissure (difficile, M2).

## Module Rust concerné et état

`crates/physics-deformable` (créée le 6 décembre 2026, première étape de M1) : matériau, maillage en tétraèdres (`TetMesh::block`), énergie, forces et rigidité corotationnelles, équilibre statique. **Fait et vérifié** : mouvement rigide, invariance par rotation, conservation, force = −gradient de l'énergie, barre en traction exacte à `1e-8`, poutre en porte-à-faux convergente (voir les [cas de référence](../../../validation/reference-cases.md)). **Dynamique faite** (Euler implicite et règle des trapèzes, `Solid::step`) : conservation de la quantité de mouvement et de l'énergie (trapèzes), vibration de la poutre (période `0,57` à `0,89` de la théorie selon le maillage, verrouillage). **Chaleur faite** (conduction, dilatation libre et contrariée, couplage à sens unique ; voir ci-dessous). **Contacts faits** avec des obstacles fixes (plan, boule, boîte) : les sommets posés sur une surface sont tenus dans l'équation de Newton (ensemble actif implicite, relâché si le sommet tire), le frottement de Coulomb borne la vitesse tangentielle retirée par `μ J / m` (`J` poussée normale du pas). Un « résoudre puis projeter » injecte de l'énergie pour un solide raide à grand pas (colonne instable), d'où l'implicite. **Pas encore fait** : ordre en temps des trapèzes mesuré proprement, amortissement de Rayleigh, propriétés dépendant de la température, couplage avec les pièces rigides de `physics-structures`.

**Corps rigides mobiles (fait)** : `RigidBody` (boule ou boîte, 6 degrés de liberté, charge extérieure) et `Solid::step_with_bodies`. La surface du corps avance pendant le pas : un sommet tenu dessus a un déplacement normal imposé `u·n h`, `u = v + ω × r`. Le solide rend l'impulsion normale `J = max(0, −n·F) h` (plus le frottement) ; le corps reçoit son opposé, `Δv = (h F_ext + ΣJ)/M`, `Δω = I⁻¹(h τ_ext + Σ r × J)`. Les vitesses du corps sont cherchées par point fixe avec relaxation d'Aitken (un corps léger sur un solide lourd ne diverge pas). Le gradient conjugué reprojette le résidu à chaque tour : une normale oblique laisse sinon une erreur d'arrondi dans la direction contrainte, jamais éliminée (CG divergeait au premier contact d'une boule).

**Mesuré le 6 décembre 2026 — verrouillage** : la flèche de la poutre n'atteint que 79 % de la théorie avec 4 éléments dans l'épaisseur et 96 % avec 12 (ordre `≈ 1,6`). Pour SimulMax, des éléments d'ordre supérieur (tétraèdres quadratiques) ou une formulation anti-verrouillage seront nécessaires ; à étudier avant M2.
