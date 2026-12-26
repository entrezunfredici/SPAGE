# Étude F0 — Méthodes de simulation des fluides

**Suite (25 décembre 2026).** F1 est fait sur grille ([fiche](incompressible-flow.md), [ADR 0029](../../../design/adr/0029-grid-projection-for-flows.md)). F2 l'est aussi, par fraction de volume ([fiche](free-surface.md), [ADR 0030](../../../design/adr/0030-volume-of-fluid-for-free-surfaces.md)). F3 couple les corps à la même grille ([fiche](floating-bodies.md), [ADR 0031](../../../design/adr/0031-coupled-pressure-for-floating-bodies.md)). L'étude ci-dessous est laissée telle quelle.

**Statut.** Étude du jalon F0 de la [feuille de route](../../../project/roadmap.md), **sans code**, ouverte le 24 décembre 2026 à la demande du responsable du projet. Aucun choix n'est fait ici : un choix durable se consigne dans un ADR, après validation du responsable. Cette fiche prépare cette décision. Cadre : [ADR 0011](../../../design/adr/0011-fluid-simulation.md) (SimulMax résout le fluide ; Optimix choisit un palier P0 à P3), [ADR 0023](../../../design/adr/0023-gpu-for-physics.md) (GPU), [ADR 0024](../../../design/adr/0024-simulmax-and-optimix-as-settings.md).

## Ce qui a été lu, et ce qui ne l'a pas été

La règle 11 d'`AGENTS.md` demande d'ouvrir une source avant de la citer. État honnête :

| Source | Lecture |
| --- | --- |
| Kramer et al. 2021, *Energies* 14(2), 269 | Début de l'article lu textuellement (environ 40 000 caractères sur 116 000) ; le reste (tableaux, discussion, conclusions) n'est connu que par un résumé non vérifié |
| Boniou, Schmitt, Vié 2021, arXiv 2106.01864 | Résumé et début lus ; la partie quantitative (résultats chiffrés) n'est connue que par un résumé non vérifié, le PDF n'a pas été décodé |
| Bender et Koschier 2015 (DFSPH) | **Non lu** : le PDF est récupéré mais pas extrait ; les affirmations ci-dessous viennent d'un résumé de recherche |
| Akinci et al. 2012 | **Non lu** : le PDF dépasse la limite de 10 Mo ; résumé de recherche seulement |
| Violeau et Rogers 2016, Batty et al. 2007, Ghia et al. 1982, Martin et Moyce 1952, Bridson | **Non lus** : résumés de recherche et notices bibliographiques seulement |

Tout chiffre marqué *(résumé)* est à vérifier à la source avant d'être utilisé comme critère.

## Besoins du projet qui contraignent le choix

1. **`f64` partout par défaut** (règle 3). Sur GPU, le `f64` est 16 à 64 fois plus lent que le `f32` d'après la documentation de `wgpu` citée dans l'ADR 0023, et les sommes par atomiques flottantes ne sont pas déterministes. Un solveur de fluide sur GPU suppose donc une décision explicite sur la précision.
2. **Mêmes bits avec 1 ou 16 fils** (ADR 0021) : tout solveur retenu doit avoir des réductions déterministes.
3. **Couplage avec les corps rigides** (V0.4, faite) **et les solides déformables** (M1, en cours) : le fluide agit sur eux et eux sur lui.
4. **Surface libre et vagues** (F2) puis oscillation d'une sphère flottante (F3).
5. **Paliers P0 à P3** (ADR 0011) : la méthode retenue doit pouvoir être dégradée proprement vers un modèle plus grossier.
6. **Matière transformable** ([ADR 0013](../../../design/adr/0013-transformable-matter.md)) : la fusion passe aux « particules sur grille » ; un fluide à particules ou à grille hybride se raccorderait plus naturellement à elle qu'un fluide purement sur grille. C'est un argument de cohérence, pas une preuve.
7. **Pas d'abstraction avant le besoin** (règle 5) : une première version doit tenir en une crate `physics-fluids`, headless, sans dépendance de rendu.

## Familles de méthodes

### A. Grille eulérienne, projection de pression, suivi de surface

- **Principe.** Équations de Navier-Stokes incompressibles sur grille décalée (MAC), avance en temps par projection : on résout une équation de Poisson pour la pression afin que la vitesse soit à divergence nulle. La surface libre se suit par volume de fluide (VOF), par ensemble de niveau (*level set*) ou par leur couplage (CLSVOF).
- **Ce que disent les sources.**
  - Comparaison de quatre méthodes de capture d'interface (VOF avec PLIC, ensemble de niveau standard, ensemble de niveau conservatif précis ACLS, CLSVOF) sur dix cas : Boniou, Schmitt et Vié, arXiv:2106.01864. Conclusion textuelle de leur résumé : toutes donnent des résultats raisonnables ; VOF, CLSVOF et ACLS créent de petites structures artificielles ; l'ensemble de niveau standard souffre de problèmes de conservation à la limite de résolution ; CLSVOF est la plus prometteuse **dans leur cadre bas Mach** grâce à ses propriétés de conservation et à sa topologie. Les chiffres (pertes de masse jusqu'à 4 % pour l'ensemble de niveau standard, ordre 2 sur l'onde amortie) sont *(résumé)*.
  - Le cadre est celui de deux phases en bas Mach ; il n'est pas démontré pour une surface libre liquide-vide.
- **Atouts.** Précision d'ordre 2 atteignable, solutions de référence analytiques abondantes (voir plus bas), conservation de la masse très bonne en VOF, parallélisme de grille régulier. Le couplage avec des corps rigides sur grille est publié : Batty, Bertails et Bridson, *ACM Trans. Graph.* 26(3), 2007, formulation variationnelle (minimisation d'énergie cinétique), système symétrique semi-défini positif, grille cartésienne grossière *(résumé)*.
- **Limites.** Dissipation numérique de l'advection ; la grille cartésienne impose un domaine borné (problème avec des planètes) ; la surface libre fine et les éclaboussures demandent du raffinement adaptatif ; la matrice dense des corps rigides ralentit le gradient conjugué (limite que les auteurs signalent eux-mêmes *(résumé)*).

### B. Hydrodynamique à particules lissées (SPH)

- **Principe.** Le fluide est un ensemble de particules qui portent masse, vitesse et pression ; les opérateurs sont des sommes pondérées sur les voisines. Variante faiblement compressible (WCSPH, équation d'état) ou incompressible (ISPH, DFSPH).
- **Ce que disent les sources.**
  - Revue : Violeau et Rogers, *Journal of Hydraulic Research* 54(1), 2016, pp. 1-26 (formulations, conditions aux limites, multi-fluides, adaptativité, matériel) ; **texte non lu**.
  - DFSPH, Bender et Koschier (2015, étendu en 2017) : deux solveurs de pression implicites (divergence nulle, densité constante), compression de volume sous 0,01 %, accélérations de plus de 20 par rapport à l'état de l'art de l'époque *(résumé, non lu)*.
  - Couplage rigide-fluide bidirectionnel par particules de bord, qui conserve la quantité de mouvement et n'exige pas de normales de surface : Akinci et al., *ACM Trans. Graph.* 31(4), 2012 *(résumé, non lu)*.
- **Atouts.** Surface libre, éclaboussures, fragmentation sans suivi d'interface ; masse conservée par construction ; couplage avec des formes quelconques par échantillonnage de surface (cohérent avec l'esprit « formes ouvertes » de l'ADR 0015) ; domaine non borné ; raccord naturel avec des particules pour la fusion (ADR 0013).
- **Limites.** Précision souvent d'ordre 1 ou moins près des bords et de la surface ; bruit de pression ; la validation quantitative serrée est plus difficile qu'en grille. Les comparaisons mesurées dans la littérature montrent des écarts de quelques pour cent avec les méthodes de grille sur la rupture de barrage : une source de recherche rapporte jusqu'à 5 % puis 1 % en divisant la taille des particules par deux *(résumé)*. Le coût suit le nombre de particules, donc une couche fine de fluide se paie cher.

### C. Boltzmann sur réseau (LBM)

- **Principe.** Fonctions de distribution sur un réseau, étapes de collision et de propagation locales.
- **Ce que disent les sources.** La recherche n'a pas fourni de revue de la surface libre en LBM sur GPU avec précision et haut Reynolds ensemble. Les mémoires trouvées signalent le calcul de la courbure comme difficulté principale et des accélérations d'un ordre de grandeur sur GPU *(résumés)* ; la méthode vaut pour les faibles nombres de Mach *(résumé)*.
- **Atouts.** Très local, très parallèle, facile sur GPU.
- **Limites pour ce projet.** Stabilité à haut Reynolds et à grands rapports de densité, précision en `f64` non étudiée dans ce qui a été trouvé, couplage avec des solides déformables plus complexe. **Éléments insuffisants pour la comparer sérieusement** : à reprendre avec de vraies sources si cette famille est retenue comme candidate.

### D. Hybrides (PIC/FLIP, particules sur grille)

- **Principe.** Les particules portent la vitesse et advectent ; la pression se résout sur grille. FLIP réduit la dissipation numérique du PIC *(résumé)*.
- **Intérêt.** C'est le compromis le plus proche des « particules sur grille » prévues pour la fusion par l'ADR 0013 ; la surface libre y est portée par les particules, la pression par la grille. Bridson, *Fluid Simulation for Computer Graphics*, est la référence d'ensemble ; **non lu** ici.

## Comparaison par critères

Les notes qualitatives sont celles que les résumés de sources permettent d'écrire ; elles ne sont **pas** des mesures sur ce moteur.

| Critère | Grille + VOF/CLSVOF | SPH incompressible | LBM | FLIP / hybride |
| --- | --- | --- | --- | --- |
| Précision attendue | Ordre 2 | Ordre 1 à 2, bruit de pression | Ordre 2, bas Mach | Ordre 2 sur grille, advection peu dissipative |
| Conservation de la masse | Très bonne (VOF) | Par construction | Bonne (modèles VOF-LBM) | Par particules, divergence résolue sur grille |
| Surface libre, éclaboussures | Raffinement requis | Naturelle | Difficile (courbure) | Naturelle |
| Couplage rigide | Publié (Batty 2007) | Publié (Akinci 2012) | À étudier | Publié (grille) |
| Couplage solides déformables | À concevoir | Publié (Akinci 2013, non lu) | À étudier | À concevoir |
| Domaine non borné | Non | Oui | Non | Partiel |
| `f64` + déterminisme | Facile (grille régulière, CPU) | Voisinage et sommes à ordonner | Facile mais GPU `f32` | Mixte |
| GPU | Bon | Bon (surtout `f32`) | Très bon | Moyen |
| Cas de validation analytiques | Nombreux | Rares (rupture de barrage, hydrostatique) | Nombreux (Poiseuille, Taylor-Green) | Ceux de la grille |

## Cas de validation proposés

À fixer à partir des sources avant chaque jalon (exigence de la feuille de route). Candidats :

| Cas | Jalon | Solution de référence | Statut de la source |
| --- | --- | --- | --- |
| Hydrostatique : fluide au repos, `p = ρ g (z_s - z)` | F1 | Analytique | Évident ; aucune source à lire |
| Écoulement de Couette et de Poiseuille plans | F1 | Analytique (profils linéaire et parabolique) | À citer d'un manuel |
| Vortex de Taylor-Green 2D : `u = sin x cos y e^{-2νt}`, décroissance exponentielle | F1 | Analytique ; mesure de l'ordre de convergence par l'erreur `L²` à `t` fixé | Plusieurs articles l'utilisent ; **formulation à vérifier à la source originale** |
| Cavité entraînée, `Re` = 100, 400, 1000 | F1 | Profils de vitesse tabulés de Ghia, Ghia et Shin, *J. Comput. Phys.* 48, 1982, pp. 387-411 | Tables **non lues** à la source |
| Rupture de barrage (colonne d'eau) | F2 | Mesures de Martin et Moyce, *Phil. Trans. R. Soc. A*, 1952 | **Article original non lu** ; la littérature l'emploie comme référence usuelle |
| Sphère flottante en chute libre (descente puis oscillation) | F3 | Mesures de Kramer et al. 2021 : sphère de 300 mm de diamètre, demi-immergée, lâchée de `0,1 D`, `0,3 D` et `0,5 D` ; incertitude à 95 % d'environ 0,3 % de la hauteur de lâcher ; jeu de données en matériel supplémentaire de l'article | Lu textuellement en partie ; masse (7,056 kg) et périodes issues d'un résumé non vérifié |
| Conservation de la masse et de la quantité de mouvement | F1 à F3 | Bilans | Critère, pas une source |

Lien avec l'existant : la fiche [poussée et masse ajoutée](../mechanics/buoyancy.md) donne la sphère flottante au niveau P0 (modèle de calotte, masse ajoutée `½ ρ V`). Un solveur F3 devrait retrouver la poussée statique d'Archimède comme cas limite, et se comparer à la sphère P0 pour le palier Optimix.

## Questions ouvertes pour la décision

1. **Domaine d'abord : bac à sable ou planète ?** Un fluide sur grille cartésienne est borné ; un monde de la taille d'une planète exige particules ou grilles adaptatives. Le choix pour F1 peut différer du choix long terme.
2. **`f64` ou `f32` pour le fluide ?** Le projet impose `f64` ; le GPU le pénalise de 16 à 64 fois. Mesurer avant de dévier (règle 6).
3. **Un seul solveur ou deux ?** Une méthode de grille pour F1 (vérification fine contre des solutions analytiques) puis une méthode à particules pour la surface libre est possible mais double le travail ; l'ADR 0011 n'interdit pas de choisir plus d'une famille.
4. **Turbulence.** L'ADR 0011 admet un modèle de turbulence déclaré quand toutes les échelles ne peuvent pas être résolues ; lequel (LES, RANS) n'est pas étudié ici.
5. **Couplage fluide-solide déformable.** Hors périmètre de cette étude ; à examiner quand M1 sera clos.

## Premier avis (non décisionnel)

À vérifier par le responsable ; ce n'est pas un choix.

- **F1 (écoulement sans surface libre) :** une méthode de grille (MAC, projection) est la plus facile à valider rigoureusement : les cas analytiques ci-dessus existent, l'ordre de convergence se mesure, le calcul se fait en `f64` sur CPU, déterministe. Elle sert aussi de référence pour contrôler un solveur à particules plus tard.
- **F2/F3 (surface libre, flottaison) :** deux pistes restent ouvertes : CLSVOF sur grille (conservation, topologie) ou SPH incompressible (surface libre naturelle, couplage par particules de bord). **L'étude ne tranche pas** : les articles décisifs (DFSPH, Akinci, Violeau et Rogers, Batty) n'ont pas été lus.
- **LBM :** retirée de la liste courte faute de sources suffisantes, pas parce qu'elle est écartée.

## Prochaines lectures (avant l'ADR)

1. Kramer et al. 2021, texte complet et jeu de données (périodes, amortissement, tolérances) ; c'est le critère de sortie de F3.
2. Violeau et Rogers 2016, pour juger de la précision réelle du SPH en surface libre.
3. Bender et Koschier 2015 et Akinci et al. 2012, pour le coût et la conservation du couplage rigide.
4. Batty, Bertails et Bridson 2007 et Bridson, *Fluid Simulation for Computer Graphics*, pour le couplage sur grille.
5. Ghia, Ghia et Shin 1982 (tables) et Martin et Moyce 1952 (mesures).
6. Une revue de la CFD pour structures flottantes (piste citée par l'ADR 0011, jamais ouverte).
