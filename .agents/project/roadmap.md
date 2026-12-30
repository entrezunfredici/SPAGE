# Feuille de route

L'ambition long terme est maintenue. Chaque jalon livre quelque chose d'exécutable et de vérifié avant d'ouvrir le suivant.

## Socle et mécanique

| Jalon | Livrable | Critère de sortie |
| --- | --- | --- |
| V0.0 Fondations | Toolchain, workspace Cargo, intégration continue | Formatage, Clippy et tests passent depuis la racine et en CI |
| V0.1 Translation | Pas fixe, particule, gravité uniforme, intégrateur, CLI et export CSV | Mouvement libre, chute, convergence, projectile et export vérifiés |
| V0.2 Forces dépendant de l'état | Ressort, traînée, comparaison d'intégrateurs | Oscillateur harmonique : convergence, stabilité et énergie vérifiées. Cas de référence pour la traînée |
| V0.3 Collisions | Plusieurs corps, formes quelconques sans rotation, rebonds et appuis | Chocs élastiques et inélastiques comparés aux bilans attendus ; comportement aux grandes vitesses documenté |
| V0.4 Corps rigides et référentiels | Orientation, inertie, moments (faits), référentiels accélérés ou en rotation | Rotation libre : bilans du moment cinétique et de l'énergie. Forces fictives comparées au calcul en référentiel inertiel |
| V0.5 Contacts et contraintes | Frottement (fait), empilements robustes, articulations, liaisons qui cèdent | Pile de boîtes stable sur une durée fixée ; plan incliné et pendule comparés à des références ; démonstration du mur frappé qui se brise aux liaisons |

Avant la V0.3, la représentation des corps doit tenir compte des référentiels et des niveaux de détail ([ADR 0007](../design/adr/0007-reference-frames-and-simulation-modes.md)). Jusqu'au mode Optimix, tout est simulé : c'est SimulMax.

## Modes du bac à sable

Menu d'accueil jeu ou laboratoire, précision réglable, casse précise et adaptative, relecture, sauvegarde des scénarios et des relectures : faits ([ADR 0007](../design/adr/0007-reference-frames-and-simulation-modes.md)). **Déformation, en cours de validation (M1)** (éléments finis en tétraèdres, SimulMax ; modèles légers pour Optimix à voir, [ADR 0013](../design/adr/0013-transformable-matter.md)) ; modèle et critères de sortie à définir avec des sources.

## Grandes scènes et mode Optimix

Ces jalons sont headless : la zone observée est une donnée du scénario. Ils peuvent donc avancer avant ou après le rendu.

| Jalon | Livrable | Critère de sortie |
| --- | --- | --- |
| G1 N corps (fait en local en solveur autonome, [ADR 0053](../design/adr/0053-gravitation-and-relativity.md) ; non couplé aux pièces) | Gravitation mutuelle entre corps, en SimulMax | Orbite à deux corps comparée à la solution analytique ; bilans d'énergie et de quantités de mouvement ; coût mesuré selon le nombre de corps |
| G2 Optimix, gravité | Critère d'influence, regroupement des petits corps, niveaux de détail | Écart avec SimulMax sous un seuil fixé à l'avance ; gain mesuré ; corps rapide approchant la zone observée bien suivi ; transitions sans saut |

G1 demande la V0.3. Les autres domaines définiront leur propre critère d'influence quand ils existeront.

## Fluides

Choix et paliers dans l'[ADR 0011](../design/adr/0011-fluid-simulation.md). Ces jalons sont headless et demandent la V0.4 pour le couplage avec des objets. Les cas de référence précis sont à fixer à partir des sources avant chaque jalon.

| Jalon | Livrable | Critère de sortie |
| --- | --- | --- |
| F0 Étude | Comparaison des méthodes à partir des sources, ADR de choix | Méthode choisie avec ses limites et ses cas de validation |
| F1 Écoulement (fait en local, [ADR 0029](../design/adr/0029-grid-projection-for-flows.md)) | Solveur d'un fluide sans surface libre | Solutions analytiques et cas de référence publiés ; convergence en maillage et en temps |
| F2 Surface libre (fait en local, [ADR 0030](../design/adr/0030-volume-of-fluid-for-free-surfaces.md)) | Vagues et surface déformable | Cas publié avec mesures ; conservation de la masse |
| F3 Couplage (fait en local, [ADR 0031](../design/adr/0031-coupled-pressure-for-floating-bodies.md)) | Action réciproque entre fluide et corps | Oscillation d'une sphère flottante comparée aux mesures de Kramer et al. (2021) |
| F4 Paliers Optimix | Choix du niveau de modèle et raccords | Écart avec SimulMax sous un seuil fixé ; gain mesuré |
| F5 Air lent avec chaleur (fait en local, [ADR 0034](../design/adr/0034-slow-warm-air.md)) | Convection naturelle dans une boîte pleine d'air | Seuil de convection et cavité de de Vahl Davis (1983) |
| F6 Objets dans l'air et grands écarts de température (fait en local, [ADR 0035](../design/adr/0035-expanding-gas-and-bodies-in-air.md)) | Air et corps qui agissent l'un sur l'autre, gaz qui se dilate | Le Quéré et al. (2005), ten Cate et al. (2002), panache mesuré |
| T1 États de la matière (fait en local, [ADR 0036](../design/adr/0036-states-of-matter.md), [ADR 0037](../design/adr/0037-melting-bodies-and-boiling.md)) | État selon la température et la pression ; lave qui durcit ; pièces qui fondent ; eau qui bout | Tables IAPWS, Span et Wagner, JANAF ; Neumann ; croûte du lac d'Alae |
| F7 Feu, explosions et chimie (fait en local, [ADR 0038](../design/adr/0038-fire-explosions-and-chemistry.md)) | Réactions et équilibre ; nappes et bois qui brûlent ; ondes de choc | McCaffrey (1979), Díaz et Rigby (2022), Sedov, calculs de Cantera |
| F8 Eau hors des bassins (fait en local, [ADR 0039](../design/adr/0039-shallow-water.md)) | Nappe peu profonde, jet, pièces portées, poussées et mouillées | Ritter, Stoker, Thacker, barrage-poids |
| F9 Deux liquides, bassins remplis, toits et flammes déviées (fait en local, [ADR 0040](../design/adr/0040-two-liquids-and-poured-tanks.md)) | Pétrole sur l'eau ; eau versée dans les bassins ; nappes en hauteur ; pièces dans l'air du feu | Onde entre deux liquides, bilans de volume |
| T1 Principes, transformations et machines (fait en local, [ADR 0041](../design/adr/0041-two-laws-and-heat-engines.md)) | Travail, entropie, cycles entre deux thermostats, scène `machine` | Tests analytiques et exercice de centrale à vapeur |
| T2 Gaz et eau enfermés entre des pièces (fait en local, [ADR 0044](../design/adr/0044-gas-enclosed-by-parts.md)) | Pression, chaleur, ébullition et fuite dans toute boîte construite, scènes `piston` et `vapeur` | Poids d'un piston et d'un couvercle, vidange d'un réservoir, volumes exacts |
| T3 Liaisons par contacts (fait en local, [ADR 0045](../design/adr/0045-joints-made-of-contacts.md)) | Pivot, glissière, bielle, engrenage, came et moteur en jeu, scènes `mecanismes` et `moteur` | Rapport d'engrenage, course d'une came, machine à vapeur qui tourne sans démarreur |
| T4 Inventaire d'objets et soupapes (fait en local, [ADR 0046](../design/adr/0046-object-inventory-and-linked-chambers.md)) | 14 objets fournis dont une machine à clapets commandés, objets du joueur en fichiers, gaz et eau entre volumes voisins | Chaque objet tient et se refait de son fichier ; pression limitée par le poids d'une soupape |
| C1 Oxydoréduction (fait en local, [ADR 0042](../design/adr/0042-redox-from-formation-energies.md)) | Ions et métaux, couples, piles et recharge, lithium et sodium dans l'eau, scènes `pile` et `sodium` | Table de potentiels, loi de Nernst intégrée, mesures publiées |
| C2 Mélanges, corrosion, batteries (fait en local, [ADR 0043](../design/adr/0043-mixtures-corrosion-and-alkali-blasts.md)) | Équilibre dans l'eau, rouille, batteries et leur emballement, poudres de métal, souffle du sodium et du lithium, scènes `rouille` et `melange` | pKa et solubilités des manuels, normes ISO, essais publiés |
| E1 Circuits (fait en local, [ADR 0047](../design/adr/0047-current-through-touching-parts.md)) | Courant par les contacts, échauffement, fusible, batterie, scène `circuit` | Lois de Kirchhoff et d'Ohm, tables de résistivité |
| E2 Magnétisme (fait en local, [ADR 0048](../design/adr/0048-magnetism-without-special-parts.md)) | Aimants, fer attiré, force sur un conducteur, courant né du mouvement, scène `aimant` | Formules exactes, bilans de force |
| E3 Bobines et freinage (fait en local, [ADR 0049](../design/adr/0049-coils-eddies-and-wheel.md)) | Self, transformateur, étincelle, courants de Foucault, roue qui tourne, scènes `bobine` et `roue` | Self d'une barre, chute dans un tube, bilans d'énergie |
| E4 Arcs, mémoire du fer, freinage rapide (fait en local, [ADR 0050](../design/adr/0050-arcs-memory-and-fast-braking.md)) | Arc qui dure, acier qui reste aimanté, freinage réduit et portance à grande vitesse, calculs accélérés | Formule de Reitz, quantité de mouvement, longue tige et cube |
| E5 Plaques isolées et freinage de groupe (fait en local, [ADR 0051](../design/adr/0051-lone-plates-and-group-braking.md)) | Plaque repoussée par un courant qui s'établit, plusieurs corps freinés ensemble, arcs selon le métal, rouille isolante | Charge induite, somme des forces, formule de Reitz |
| E6 Élan des contacts et fer mieux coupé (fait en local, [ADR 0052](../design/adr/0052-shared-momentum-and-finer-iron.md)) | Séparation payée par le groupe entier, fer coupé sous les bords de l'aimant, aimant calé sur une arête | Aimant image, élan de trois corps libres |
| E7 Semi-conducteurs (fait en local, [ADR 0054](../design/adr/0054-junctions-and-semiconductors.md)) | Jonctions P-N, DEL rouge et bleue, cellule solaire, transistors à jonctions et à effet de champ, scènes `diode` et `transistor` | Loi de Shockley contre dichotomie ; ombre |
| E8 Puces programmables (fait en local, [ADR 0056](../design/adr/0056-programmable-chips.md)) | Microcontrôleur, microprocesseur, mémoires, condensateur, résistance au carbone, scène `puce` | Interpréteur, broches, charge d'un condensateur |

## Matière transformable

Système retenu dans l'[ADR 0013](../design/adr/0013-transformable-matter.md). Ces jalons suivent la V0.5.

| Jalon | Livrable | Critère de sortie |
| --- | --- | --- |
| M0 Étude | Sources lues et prototypes comparés | Système confirmé ou révisé, avec ses cas de validation |
| M1 Solides et chaleur | Éléments finis en tétraèdres (corotationnel linéaire, Euler implicite) couplés à la température | Barre en traction, poutre en porte-à-faux (statique et vibration) et conduction comparées aux solutions analytiques ; rotation rigide sans énergie ; dilatation ; bilans ; convergence ([fiche](../knowledge/physics/mechanics/deformable-solids.md)) |
| M2 Rupture | Rupture dans la matière, après les liaisons | Cas publié ; conservation de la masse et de la quantité de mouvement |
| M3 Fusion | Passage aux particules sur grille près de la fusion | Chaleur latente comptée ; masse et énergie conservées au changement de méthode |
| M4 Granulats | Grains, puis représentation continue des grandes masses | Angle de talus comparé à des mesures ; coût mesuré selon le nombre de grains |

## Rendu et interaction

| Jalon | Livrable | Critère de sortie |
| --- | --- | --- |
| V0.6 Rendu minimal (entamé en avance : [ADR 0018](../design/adr/0018-engine-then-game.md)) | Fenêtre, pipeline GPU, caméra, maillages | Une même simulation tourne en CLI et alimente l'affichage |
| V0.7 Sandbox | Scènes, contrôles, sauvegarde, tracés de débogage | Pas physique indépendant de la fréquence d'affichage ; scène rechargée à l'identique |

Idée notée, non planifiée : inventaire de matériaux façon mode créatif de Minecraft (catégories, puis grille d'icônes). Icônes : symbole chimique sur tuile pour les métaux purs ; symboles combinés pour les alliages ; schéma de molécule pour les corps moléculaires ; bûches pour le bois ; motif répété entre crochets pour les polymères ; structure ou texture pour roches, céramiques, verre, béton et composites. Catégorie et icône sont de la présentation : elles vivent dans l'app, pas dans les crates de physique. À reprendre quand la liste de matériaux justifiera une grille.

## Horizon long

L'ordre se décidera à l'ouverture de chaque chantier, avec un ADR.

| Chantier | Première étape envisageable |
| --- | --- |
| Thermodynamique | Au-delà de T1 : gaz réels, mélanges, rayonnement entre corps ; moteur à combustion interne seulement après l'électricité (décision du responsable, 28 décembre 2026) |
| Chimie et dégradation | Au-delà de C2 : chimie organique, nuages de poussière, corrosion entre deux métaux |
| Construction et terrain | Pièces assemblées, puis formes libres et planètes modifiables |
| Couplage multiphysique | Échange entre deux solveurs déjà validés |
| Ondes ([ADR 0025](../design/adr/0025-scalar-waves.md)) | Propagation scalaire commune au son, à la lumière et aux vagues longues : solveur fait, couplage et affichage à décider |
| Lumière ([ADR 0027](../design/adr/0027-geometrical-optics.md)) | Solveur de rayons et mode photo du bac à sable faits, sur carte graphique ; lumière en direct débruitée en option ; remplacer le rendu actuel : à décider après essai |
| Son ([ADR 0028](../design/adr/0028-impact-sound.md)) | Chocs, cassures, glissements, appuis qui étouffent, échos et murs qui assourdissent calculés dans le bac à sable ; longue réverbération à décider |
| Électromagnétisme | Après E4 : vitesse des grands tas, courants de Foucault nés d'un courant variable ; allumage du moteur à combustion interne, réservé au responsable |
| Relativité ([ADR 0053](../design/adr/0053-gravitation-and-relativity.md), ouverte avant G1 à la demande du responsable) | Restreinte, Schwarzschild, Kerr équatorial et ondes d'une binaire faits, scène `relativite` ; en Optimix, relativité dans l'espace et Newton sur une planète (bascule à coder avec G2) |
| Radioactivité ([ADR 0055](../design/adr/0055-radioactivity-from-materials.md), demandée par le responsable) | Désintégration, chaleur et écrans des pièces faits, scène `radioactivite` |
| Neutrons, fission, fusion, plasmas ([ADR 0057](../design/adr/0057-neutron-flux-fission-plasmas.md), demandés par le responsable) | Flux à deux groupes, criticité, rayonnement diffusé, scènes `reacteur`, `fusion`, `plasma` faits ; à essayer à la main |
| Monde procédural | Système planétaire généré à partir d'une graine, reproductible et stable en simulation, après le jalon G1 ([ADR 0008](../design/adr/0008-procedural-world.md)) |
| Rendu avancé | Matériaux, éclairage, lancer de rayons |
| Moteur de jeu | Ressources, gameplay, éditeur |

## Prochaine action

Les jalons V0.0 à V0.5 sont terminés (V0.2 à V0.5 vérifiées en local, pas encore toutes en intégration continue ; l'essai à la main de la casse par l'auteur reste à faire). Ordre fixé par le responsable les 25 et 26 décembre 2026 : liquides (F1 à F3, viscosité et tension de surface, faits en local), puis les gaz (air lent, grands écarts et objets dans l'air faits en local ; feu et explosions plus tard, avec la thermodynamique, F7), enfin les états de la matière (T1 fait en local, avec l'ébullition et des pièces qui rétrécissent en fondant ; fonte avec sa vraie forme : M3). M1 est en cours de validation. Voir l'[état actuel](current-state.md).

Les étapes détaillées sont dans la [boucle de simulation](../design/simulation-loop.md) et les [cas de référence](../validation/reference-cases.md). La présentation des phases figure dans le [README](../../README.md).
