# ADR 0023 — Le GPU pour la physique

- **Statut** — acceptée, révisable (validée par l'auteur le 20 décembre 2026)
- **Date** — 19 décembre 2026

## Contexte

L'audit de performance des contacts (étapes 1 à 11, [état actuel](../../project/current-state.md)) prévoyait d'étudier le GPU après la résolution adaptative. Cette étude ne contient pas de code ni de mesure sur GPU. Elle confronte ce qu'on sait du moteur et des méthodes publiées aux règles du projet.

Ce que le moteur dépense aujourd'hui (mesure 11a, mode interactif, 16 fils) :

- **Tas** : la résolution des appuis (Gauss-Seidel accéléré par NNCG) et les contacts de fin de pas dominent.
- **Casse et effondrements** : les chocs (avancée conservative, GJK) et la séparation dominent ; le solveur des appuis ne pèse que 0,4 ms par pas.
- **Déformable** (ADR 0021) : 24 576 tétraèdres, 187 ms par pas sur 16 fils.

Contraintes du projet :

1. Calculs physiques en `f64` ; tout passage en `f32` doit être explicite et justifié (`AGENTS.md`, règle 3).
2. Les solveurs restent indépendants des API GPU et utilisables en headless ([architecture](../../rules/architecture.md)).
3. Mêmes bits avec 1 ou 16 fils (ADR 0021).
4. Contacts : aucune énergie créée, recouvrement borné (décision de l'auteur pour le mode interactif, 19 décembre 2026).
5. La feuille de route place le rendu (V0.6) avant tout calcul GPU de la physique.

Matériel de développement : Ryzen 7 5800H, carte graphique **intégrée** « AMD Radeon Graphics » (mémoire partagée avec le processeur), relevée par `Win32_VideoController`.

## Ce que disent les sources

- **`f64` sur GPU avec `wgpu`** (documentation de `wgpu` 31, `Features::SHADER_F64`, consultée le 19 décembre 2026) : « Enables 64-bit floating point types in SPIR-V shaders » ; plateforme : Vulkan seulement ; « native only » ; « 64-bit floating point operations are frequently between 16 and 64 times slower than equivalent operations on 32-bit floats ». Pas de `f64` en WebGPU. Je n'ai pas lu le passage du standard WGSL sur les types flottants (§ 6.2.4) : l'absence de `f64` dans WGSL standard est déduite de la documentation de `wgpu`, pas vérifiée dans le standard.
- **Atomiques** (même page) : `SHADER_FLOAT32_ATOMIC` existe (Metal, Vulkan), aucune atomique `f64`. Une somme par atomiques flottantes dépend de l'ordre d'exécution, donc n'est pas déterministe.
- **AVBD** (Giles, Diaz et Yuksel, « Augmented Vertex Block Descent », *ACM Transactions on Graphics* 44 (4), article 90, 2025 ; PDF des auteurs lu en entier) : méthode primale, Gauss-Seidel **par corps** parallélisé par coloration de graphe des corps, lagrangien augmenté à raideur croissante, frottement de Coulomb en cône avec bornes `μ λn` (§ 3.3). Implémentée entièrement en compute shaders DirectX 11 (§ 4) ; 110 000 blocs en 4 itérations, 3,5 ms par image (9,8 ms avec la détection) sur une RTX 4090 (figure 1). Elle supporte bien les grands rapports de masses (§ 5.2 : pendule de 50 corps, rapport 50 000:1, là où les méthodes duales comme la nôtre échouent). Mais :
  - pour corriger l'erreur de position, elle ajoute **volontairement** de l'énergie, à la manière de Baumgarte (§ 5.6) ; n'en ajouter aucune demande une seconde résolution (post-stabilisation de Cline et Pai 2003), que les auteurs n'utilisent pas ;
  - avec un nombre d'itérations borné, les contraintes dures ne sont pas garanties (§ 3) ;
  - la propagation des forces le long d'une chaîne de corps demande plusieurs images (§ 6, limites) ;
  - Euler implicite d'ordre 1 : dissipation d'énergie aux grands pas (§ 6).
- **Partage des masses** (Tonge, Benevolenski et Voroshilov, « Mass splitting for jitter-free parallel rigid body simulation », *ACM Transactions on Graphics* 31 (4), 2012, connu **par résumé** seulement) : Jacobi projeté parallèle où la masse de chaque corps est divisée par son nombre de contacts dans la masse effective.
- **Coloration de graphe pour Gauss-Seidel** (Fratarcangeli, Tibaldo et Pellacini, « Vivace », *ACM Transactions on Graphics* 35 (6), 2016, **non lu**, cité par AVBD) : les inconnues d'une même couleur sont résolues en parallèle.

## Options examinées

- **A. Porter le solveur des contacts sur GPU maintenant** — rejeté.
  - Notre Gauss-Seidel est séquentiel ; une version GPU change de méthode (coloration, Jacobi avec partage des masses, ou AVBD). Elle converge autrement : toutes les empreintes, tolérances et garanties seraient à revalider.
  - AVBD, la plus aboutie, crée de l'énergie par conception (§ 5.6). C'est contraire à la contrainte 4, sauf à payer une seconde résolution.
  - En `f64`, seul Vulkan est possible, 16 à 64 fois plus lent que le `f32` selon `wgpu`. Sur une carte intégrée, rien n'indique que ce serait plus rapide que les 16 fils du processeur ; ce n'est pas mesuré.
  - En `f32`, il faudrait justifier la précision (contrainte 1) : les recouvrements mesurés vont jusqu'à `1e-10 m` et les tolérances jusqu'à `1e-4` relatif, à rapprocher des `~1e-7` relatifs du `f32`.
  - Le déterminisme (contrainte 3) demanderait des réductions ordonnées, sans atomiques flottantes.
  - Les pas lents de la casse viennent des chocs et de la séparation, pas du solveur ; l'avancée conservative traite les chocs un par un, dans l'ordre du temps, ce qui ne se parallélise pas tel quel.
- **B. GPU pour la seule détection large (paires candidates)** — reporté. Utile au-delà de dizaines de milliers de corps (AVBD : 6,3 à 7,2 ms de détection sur GPU pour leurs grandes scènes) ; nos scènes en comptent au plus quelques milliers, et la recherche des paires n'y domine pas.
- **C. GPU pour le déformable (forces par élément et gradient conjugué)** — candidat le plus naturel, reporté. Calcul régulier par élément, déjà assemblé « par sommet » de façon déterministe (ADR 0021). À reconsidérer quand des blocs de plus de 10⁵ tétraèdres seront nécessaires.
- **D. Pas de GPU pour la physique pour l'instant ; conditions de reprise écrites** — proposé.

## Décision

Option D.

1. Aucun calcul de physique sur GPU avant le jalon de rendu (V0.6) ; le GPU reste au rendu (ADR 0005, 0018).
2. Conditions pour rouvrir la question, chacune vérifiée par une mesure :
   - une scène cible où un calcul **régulier** domine le pas (forces du déformable, détection large), mesurée sur CPU ;
   - un micro-banc `wgpu` sur la machine cible, hors des crates de physique : un noyau représentatif en `f32` puis en `f64` (Vulkan), comparé aux 16 fils du CPU, transferts et synchronisation compris ;
   - si `f32` : l'écart à la référence `f64` mesuré sur les cas de [validation](../../validation/reference-cases.md), et la justification écrite (contrainte 1) ;
   - un résultat déterministe (mêmes bits d'une exécution à l'autre).
3. Si la question est rouverte : une crate dédiée en dehors des crates de physique, qui reçoit le travail par une interface du cœur, comme `Compute` (ADR 0021). Les solveurs ne connaissent pas `wgpu` (contrainte 2).
4. Méthode à retenir alors pour les contacts, si un jour ils passent sur GPU : AVBD est la référence à évaluer (grands rapports de masses), avec la post-stabilisation pour ne pas créer d'énergie, mesurée contre la méthode actuelle.

## Conséquences

- Rien ne change dans le code.
- Le défaut connu des grands rapports de masses avec frottement ([fiche des contacts](../../knowledge/physics/mechanics/contacts.md), limites) reste ouvert : AVBD le traite, mais au prix d'une autre méthode et d'énergie ajoutée.
- À réviser si la machine cible change (carte graphique dédiée avec un bon débit `f64`), ou si un mode interactif en `f32` est un jour justifié.
