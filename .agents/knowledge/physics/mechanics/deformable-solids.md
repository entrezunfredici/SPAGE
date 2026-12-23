# Solides déformables — éléments finis en tétraèdres (jalon M0)

**Statut :** implémenté en partie (M1), voir « Module Rust » ci-dessous. Décision de principe : [ADR 0013](../../../design/adr/0013-transformable-matter.md) (SimulMax = réalisme maximal ; Optimix = temps réel, modèles légers à voir).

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

où `K = −∂f/∂x` (symétrique, définie positive), `f_d = −β K v` l'amortissement de Rayleigh, puis `v ← v + Δx/h`. Résolution par gradient conjugué préconditionné (Jacobi) ; si le maillage permet une **factorisation directe** bon marché (Cholesky en profil après renumérotation de Cuthill-McKee inverse, George et Liu 1981, ch. 4 ; coût `Σ largeur²` des lignes `≤ 5e7`), le gradient conjugué n'a droit qu'au nombre d'itérations qui coûte autant qu'elle, puis on factorise `P A P + (I − P)` (`P` : projection des sommets bloqués ou tenus). Un système bien conditionné (solide mou) garde donc exactement son résultat ; une barre d'acier fine, où le gradient conjugué faisait `~1 700` itérations par itération de Newton, passe à la factorisation (mesuré le 24 décembre 2026 : barre de 2 m, 480 tétraèdres, `27,8 → 2,5 ms` par pas ; même solution à `1e-9` de la flèche près) ; `K` (rotations gelées) est assemblée une fois par résolution, par blocs `3 × 3` (un par paire de sommets voisins) : `K_ab = W s e [μ (q_a·q_b) I + μ q_b q_aᵀ + λ q_a q_bᵀ]`, `q_c = R g_c`, `g_c` lignes de `D_m⁻¹`, `g₃ = −g₀ − g₁ − g₂`, `s` dilatation thermique, `e` facteur du module ; chaque ligne additionne ses éléments dans l'ordre croissant (mêmes bits quel que soit le nombre de fils). L'amortissement au début et à la fin du pas garde le produit élément par élément (un seul produit). Avec `h → ∞` : problème **quasi statique** `K Δx = f` (utile pour la flèche d'une poutre à l'équilibre).

## Chaleur (M1, étape 3)

**Équations** (lois classiques, **non relues dans une source pendant cette étude** : à vérifier dans un ouvrage de transfert thermique ou d'éléments finis, par exemple Incropera ou Bathe) :

- Conduction (loi de Fourier) : `ρ c ∂T/∂t = ∇·(k ∇T) + q`, avec `k` conductivité (W/m/K), `c` chaleur massique (J/kg/K), `q` puissance volumique (W/m³).
- Éléments linéaires : capacité concentrée `C_i = Σ ρ c W / 4`, conductance d'élément `k W G Gᵀ` (`G` : gradients des fonctions de forme, lignes de `D_m⁻¹`), Euler implicite `(C/h + K_T) T' = (C/h) T + q`, résolu par gradient conjugué ; bord sans condition = **isolé** (condition naturelle).
- Dilatation thermique libre : `F = F_e (s I)`, `s = 1 + α (T̄ − T_ref)` par élément (`T̄` : moyenne des quatre sommets). Énergie `s³ W Ψ(F/s)`, première contrainte de Piola `s² P(F/s)`, rigidité `s · dP`. À `T = T_ref` on retrouve le modèle isotherme.

**Propriétés dépendant de la température (13–14 décembre 2026).** `Curve` : table `(T, valeur)`, interpolation linéaire, valeur constante hors table (choix de modélisation, pas une extrapolation physique). `k(T)` et `c(T)` : forme enthalpie `m [h(T') − h(T)]/Δt + K(T')T' = q`, `h = ∫ c dθ` (énergie conservée exactement), Newton sur la capacité et point fixe sur `k` évaluée à la température moyenne de chaque tétraèdre (ordre 1 en maillage mesuré). `α(T)` : coefficient **tangent**, déformation `ε(T) = ∫_{T_ref}^{T} α dθ` (la forme sécante `α_s = ε/(T − T_ref)` en découle ; définitions tangente/sécante : documentation de Abaqus, COMSOL et Ansys, trouvée par recherche web, **pas un manuel**). `E(T) = E · f(T)`, `f` facteur de réduction par élément à sa température moyenne, `ν` constant (usage de l'Eurocode 3, EN 1993-1-2, `k_E,θ` : **valeurs numériques non vérifiées à la source, aucune table de la norme n'est codée**). Pas de dépendance de `ρ` ni de `ν` à la température ; la déformation thermique reste une dilatation isotrope `s = 1 + ε`.

**Sources des formules thermiques (recherche web du 14 décembre 2026, aucun manuel consulté).** Structure `(K + C/Δt) Tⁿ⁺¹ = F + (C/Δt) Tⁿ` (Euler implicite, inconditionnellement stable, ordre 1), matrice de capacité `∫ ρc Nᵀ N` et de conduction `∫ Bᵀ k B` : [Space-Time Multigrid Methods…, arXiv 2505.10168](https://arxiv.org/pdf/2505.10168) et [Finite Element Theory for PHIMATS, arXiv 2502.16283](https://arxiv.org/pdf/2502.16283). Transformation de Kirchhoff en régime permanent (`k(T) ∇T = k₀ ∇Ψ`, `Ψ = ∫ k/k₀ dT`), utilisée pour le test à `k(T)` linéaire : [Steady-state heat transfer in a plate with temperature-dependent thermal conductivity](https://revistas.ufpr.br/reterm/article/view/70798). La forme enthalpie transitoire (`ρ c ∂T/∂t = ∂(ρ h)/∂t`, `h = ∫ c dθ`) est une réécriture sans hypothèse nouvelle ; aucune source trouvée qui la traite explicitement. **Toujours non lus à la source** : Incropera, Bathe (le chapitre sur la chaleur).

Sources thermiques complémentaires (lues en résumé de recherche, pas en intégralité) : T. G. Zieliński, notes *Heat transfer FEM* ([PDF](https://multiphysics.ippt.pan.pl/doc/ICMM_TGZielinski_HeatTransferFEM.Notes.pdf)) pour la matrice de capacité ; arXiv [1909.03355](https://arxiv.org/pdf/1909.03355) pour `c(T)` et `k(T)` dans les matrices de capacité et de conduction ; handout Rose-Hulman ME 422 pour Euler implicite et Crank-Nicolson (ordre 1 et 2). Aucune source trouvée pour la linéarisation de Newton de `k(T)` : elle reste de notre fait, validée par le test de Kirchhoff. Incropera et Bathe ne sont toujours pas lus.

**Couplage dans les deux sens (22 décembre 2026).** La déformation produit de la chaleur (`Solid::mechanical_heat`), à ajouter à la puissance du pas thermique suivant :

- **Thermoélasticité** : source `T ∂²ψ/∂T∂F : Ḟ` par volume au repos, tirée de l'énergie même de la mécanique `ψ = f(T) s(T)³ Ψ(F/s)`. Avec `g = s² P(F/s) = 2μ(sF − s²R) + λ(s tr(RᵀF) − 3s²)R`, la chaleur d'un élément sur un pas est `T̄ W (f' g + f s' ∂g/∂s) : ΔF`, avec `F` au milieu du pas et `T̄` au début. En petites déformations, on retrouve `−T (3Kα) tr ε̇` : une compression chauffe, une traction refroidit. En traction uniaxiale, `ΔT = −α T σ / (ρ c)` : c'est l'effet Kelvin (Lee et Chen 1991, cité dans [arXiv 2311.06371](https://arxiv.org/pdf/2311.06371), lu en résumé de recherche).
- **Dissipation** : le travail de l'amortissement de Rayleigh sur le pas, `wᵀ C w / h`, avec `w = h v₁` (Euler implicite) ou `h (v₀ + v₁)/2` (trapèzes). La dissipation numérique d'Euler implicite n'est pas comptée.
- **Découpage** : mécanique à température figée, puis conduction avec ces sources (découpage **isotherme**). Armero et Simo (*IJNME* 35, 1992, p. 737–766, lu en résumé de recherche) montrent qu'il n'est que **conditionnellement stable** ; leur découpage adiabatique est inconditionnellement stable. Le découpage isotherme suffit pour un couplage faible, comme dans les métaux ; le découpage adiabatique reste à faire pour un couplage fort, comme dans les élastomères.
- **Mesuré** : traction de `1e-4` d'un bloc d'acier, chaleur égale à `−α T σ V` à `2e-3` près ; compression uniforme, `T (3Kα) |tr ε| V` à `2e-3` près ; un aller-retour rend sa chaleur à `1e-9` près. Barre isolée amortie (trapèzes, `α = 0`), énergie mécanique et thermique conservée à `2e-10` près de l'énergie dissipée (54 J sur 78).
- **Pas encore fait** : la chaleur du frottement aux contacts, et l'énergie interne exacte, `ψ − T ∂ψ/∂T` plus l'énergie thermique, pour vérifier le bilan avec `α ≠ 0`.

**Hypothèses et limites** : couplage dans les deux sens par découpage isotherme (voir ci-dessus ; la chaleur du frottement est négligée) ; propriétés constantes par défaut, ou variables avec la température par tables (voir ci-dessous) ; dilatation linéaire en `ΔT` (valable pour `α ΔT ≪ 1`) ; un seul matériau par solide ; pas de rayonnement ni de convection aux bords. **Gradient non résolu** : la dilatation d'un élément suit la température moyenne de ses quatre sommets, et sa chaleur de dilatation (`c_p − c_v`) est partagée entre eux ; quand la température change sur une longueur bien plus courte qu'un élément, un sommet resté froid reçoit une part du refroidissement d'un voisin qui chauffe. Mesuré le 23 décembre 2026 (barre d'acier de 2 m, pied chauffé de 300 à 700 K en 1 s, longueur de diffusion `~5 mm`) : jusqu'à `2,3 K` sous la température de départ avec 20 éléments sur la longueur, `1,7 K` avec 40, `0,13 K` avec 80. Artefact de maillage, qui disparaît en affinant.

## Hypothèses et limites

- Éléments linéaires : déformation constante par tétraèdre ; le **verrouillage** (`ν` proche de 0,5, flexion avec peu d'éléments) n'est **pas traité dans les notes lues** : à étudier avant de valider la flexion. Mesuré le 23 décembre 2026 sur une poutre d'acier encastrée de 2 m, section `3 × 3 cm`, 2 × 2 éléments dans la section : sous son poids et `150 N ± 100 N` au bout (non amortie, elle oscille), la flèche oscille entre `1,5` et `6,3 mm` avec 20 éléments sur la longueur ; au même instant (pas 120, pied chauffé), elle vaut `5,2`, `11,3` et `18,3 mm` avec 20, 40 et 80 éléments ; la théorie statique des poutres donne environ `38 mm` pour le poids et `150 N`. La flexion des poutres fines n'est donc pas validée.
- **Couplage avec un corps rigide raide** : un bloc d'acier qui tombe sur une barre d'acier (`210 GPa`) faisait échouer le point fixe du couplage (`NotConverged("couplage rigide")`) après des pas de 1 à 53 s (mesuré le 23 décembre 2026), tant que chaque passe passait par le gradient conjugué. Avec la factorisation directe, il aboutit et le bloc se pose (test ignoré `a_steel_block_dropped_on_a_steel_bar_comes_to_rest_on_it`, qui échoue sans elle) ; mais le point fixe demande encore 15 à 25 passes par pas au repos (`60 à 120 ms`, pics `~1 s` avec sous-pas) : le contact est si raide qu'un petit écart sur la vitesse supposée du corps change beaucoup l'impulsion, et l'ensemble des sommets en contact bascule d'une passe à l'autre. Remède envisagé : couplage monolithique (corps et solide dans le même système de Newton), non fait.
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

## Contact surface–surface (M1, à implémenter) — sources trouvées le 13 décembre 2026

Défaut mesuré : le contact ne porte que sur les sommets ; une petite boule enfoncée au milieu d'une face traverse le solide (test ignoré `a_small_sphere_between_the_vertices_of_a_face_pushes_the_solid`).

Statut des sources : références **retrouvées** (existence, auteurs, année) le 13 décembre 2026 ; **aucune équation n'est lue dans le texte original**. À lire avant de figer une formule.

- Bridson, Fedkiw, Anderson, *Robust treatment of collisions, contact and friction for cloth animation*, ACM TOG 21(3), 2002, pp. 594–603 ([PDF](https://www.cs.ubc.ca/~rbridson/docs/cloth2002.pdf)). Surfaces 2D (tissu), pas des solides volumiques.
- Harmon, Vouga, Tamstorf, Grinspun, *Robust treatment of simultaneous collisions*, ACM TOG 27(3), 2008 ([PDF](https://www.cs.columbia.edu/cg/pdfs/RTSC.pdf)).
- Li, Ferguson, Schneider, Langlois, Zorin, Panozzo, Jiang, Kaufman, *Incremental Potential Contact*, ACM TOG 39(4), art. 49, 2020, DOI 10.1145/3386569.3392425 ([supplément technique](https://cims.nyu.edu/gcl/papers/2020-IPC-A-Technical.pdf)) : contact et frottement variationnels sur tétraèdres, sans interpénétration. Piste de référence pour une formulation par énergie (le contact barrière d'IPC est un cadre plus lourd que la pénalité envisagée ici).
- Alart et Curnier, *A mixed formulation for frictional contact problems prone to Newton like solution methods*, CMAME 92(3), 1991, pp. 353–375 (pages selon les notices bibliographiques ; à confirmer sur la notice de l'éditeur) : lagrangien augmenté, Newton généralisé, opérateur non symétrique.
- Laursen et Yang (Imperial College, [PDF](https://www.imperial.ac.uk/media/imperial-college/research-centres-and-groups/dynamics/laursenandyang.pdf)) et [MOOSE](https://mooseframework.inl.gov/modules/contact/tutorials/introduction/step02.html) : nœud–segment (sauts de force, verrouillage à deux passes) contre mortier (forces plus lisses).
- Wriggers, *Computational Contact Mechanics* (pénalité, lagrangien augmenté) et Simo et Laursen 1992 (lagrangien augmenté) : cités par l'assistant de recherche, **non consultés**.
- Johnson, *Contact Mechanics*, Cambridge University Press, 1985 : Hertz (1882), Cattaneo (1938) et Mindlin (1949) pour le contact tangentiel (disque d'adhérence de rayon `c`, `c/a = (1 − T/μN)^{1/3}`). La solution de Cattaneo–Mindlin est exacte pour un contact plan seulement et contient une incohérence mineure relevée par Johnson (1955). Texte du livre non consulté.
- Hertz, résultats retrouvés dans des supports de cours : pression maximale `p₀ = 3F/(2πa²)`, soit 1,5 fois la pression moyenne `F/(πa²)` ; contre un plan, `R₂ → ∞` donc `R* = R`. La loi `F = (4/3) E* √R δ^{3/2}` apparaît dans [arXiv 2006.02102](https://arxiv.org/pdf/2006.02102) (`k_H = (4/3)√R* E*`) ; définitions de `R*` et `E*` à relire dans Johnson. Valeurs recalculées pour `R = 0,05 m`, `E = 10⁶ Pa`, `ν = 0,3`, `δ = 1 mm` : `E* = 1,0989·10⁶ Pa`, `a = 7,07 mm`, `F = 10,36 N`, `p₀ = 9,89·10⁴ Pa` (calcul seul, pas une simulation).
- Verrouillage des tétraèdres P1 : Irving, Teran, Fedkiw ; remèdes (pression nodale moyenne de Bonet–Burton, F-bar) chez de Souza Neto et al. 2005 : cités, non consultés.
- Méthodes de moteur : XPBD (Macklin et al. 2016, compliance `α = K⁻¹`), cité, non consulté.
- Validation : cas Code_Aster SSNV104 ; [Dintwa, Tijskens, Ramon, *Granular Matter* 2008](https://link.springer.com/doi/10.1007/s10035-007-0078-7).

Lissage de la pénalité (heuristique, sans source) : la force normale d'un point de face est `κ S ψ(d)` avec `d` la pénétration, `ψ(d) = d² / (2ε)` pour `d < ε`, `ψ(d) = d − ε/2` au-delà, `ε = 10⁻⁴ h` (`h` : taille moyenne des faces). Sans lissage (`ψ = d₊`), la raideur saute de `0` à `κ` et Newton cycle sur un appui plat. Effet : pénétration ajoutée au repos `ε / 2`.

Heuristiques **sans source** (à calibrer par une étude de convergence) : raideur de pénalité `k_n ≈ 10 à 100 × E h`, tolérances de réussite (F à 5 %, a à 10 %, p₀ à 10–15 %), 8 à 10 éléments dans le rayon de contact, `δ/R ≲ 0,05`, 3 points de Gauss par triangle.

Plan de validation retenu (ordre) : boule entre les sommets ; patch test de pression uniforme `p = F/A` ; Hertz (bloc élastique pressé par une `Obstacle::Sphere` rigide, même problème que sphère élastique contre plan ; exposant de `F ∝ δ^{3/2}` entre 1,4 et 1,6) ; plan incliné avec frottement (`a = g(sin θ − μ cos θ)`, glissement si `tan θ > μ`) ; Cattaneo–Mindlin en second temps.

Difficulté de conception : la contrainte actuelle est portée par un sommet (`n·u = s`, projetée dans le gradient conjugué). Un contact face/arête avec la surface d'un obstacle fait intervenir plusieurs sommets (poids barycentriques) : la projection n'est plus diagonale et demande des multiplicateurs de Lagrange, une pénalité, ou une réduction à des points d'échantillonnage.

## Module Rust concerné et état

`crates/physics-deformable` (créée le 6 décembre 2026, première étape de M1) : matériau, maillage en tétraèdres (`TetMesh::block`), énergie, forces et rigidité corotationnelles, équilibre statique. **Fait et vérifié** : mouvement rigide, invariance par rotation, conservation, force = −gradient de l'énergie, barre en traction exacte à `1e-8`, poutre en porte-à-faux convergente (voir les [cas de référence](../../../validation/reference-cases.md)). **Dynamique faite** (Euler implicite et règle des trapèzes, `Solid::step`) : conservation de la quantité de mouvement et de l'énergie (trapèzes), vibration de la poutre (période `0,57` à `0,89` de la théorie selon le maillage, verrouillage). **Chaleur faite** (conduction, dilatation libre et contrariée, couplage à sens unique ; voir ci-dessous). **Contacts faits** avec des obstacles fixes (plan, boule, boîte) : les sommets posés sur une surface sont tenus dans l'équation de Newton (ensemble actif implicite, relâché si le sommet tire), le frottement de Coulomb borne la vitesse tangentielle retirée par `μ J / m` (`J` poussée normale du pas). Un « résoudre puis projeter » injecte de l'énergie pour un solide raide à grand pas (colonne instable), d'où l'implicite. **Pas encore fait** : ordre en temps des trapèzes mesuré proprement, amortissement de Rayleigh, propriétés dépendant de la température, couplage avec les pièces rigides de `physics-structures`.

**Corps rigides mobiles (fait)** : `RigidBody` (boule ou boîte, 6 degrés de liberté, charge extérieure) et `Solid::step_with_bodies`. La surface du corps avance pendant le pas : un sommet tenu dessus a un déplacement normal imposé `u·n h`, `u = v + ω × r`. Le solide rend l'impulsion normale `J = max(0, −n·F) h` en Euler implicite, et `J = P + clamp(m (v₀·n − d/h), −P, P)` avec `P = max(0, −n·F) h/2` en trapèzes (plus le frottement) : l'équation des trapèzes est multipliée par deux (`(4/h²) M (x' − x − h v) = f' + f₀ + 2 F_ext + R`), donc l'impulsion d'un résidu `R` y vaut `h R / 2` ; la vitesse normale du sommet tenu, que les trapèzes mettraient à `2 d/h − v₀`, est ramenée à celle de la surface `d/h`, et ce changement est aussi une impulsion reçue par le corps, bornée par `±P` pour ne jamais tirer et s'annuler au décollement. La pénalité des faces, prise en fin de pas, compte deux fois dans l'équation doublée : le point pousse de `κ S ψ(d)` dans les deux schémas. Avant le 15 décembre 2026, le corps recevait `h R` en trapèzes : le double (mesuré : base d'une colonne portant `98,1 N` pour `196,2 N`, `3,2 N·s` perdus sur un choc de `5,1 N·s`). Tests : `an_impact_conserves_momentum_with_both_schemes`, `a_resting_box_weighs_the_same_with_both_schemes` ; le corps reçoit son opposé, `Δv = (h F_ext + ΣJ)/M`, `Δω = I⁻¹(h τ_ext + Σ r × J)`. Les vitesses du corps sont cherchées par point fixe accéléré (Anderson) (un corps léger sur un solide lourd ne diverge pas). Le gradient conjugué reprojette le résidu à chaque tour : une normale oblique laisse sinon une erreur d'arrondi dans la direction contrainte, jamais éliminée (CG divergeait au premier contact d'une boule).

**Mesuré le 6 décembre 2026 — verrouillage** : la flèche de la poutre n'atteint que 79 % de la théorie avec 4 éléments dans l'épaisseur et 96 % avec 12 (ordre `≈ 1,6`). Pour SimulMax, des éléments d'ordre supérieur (tétraèdres quadratiques) ou une formulation anti-verrouillage seront nécessaires ; à étudier avant M2.
