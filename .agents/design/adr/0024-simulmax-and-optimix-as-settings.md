# ADR 0024 — SimulMax et Optimix : un seul moteur, des approximations déclarées

- **Statut** — acceptée (validée par l'auteur le 22 décembre 2026)
- **Date** — 22 décembre 2026

## Contexte

L'[ADR 0007](0007-reference-frames-and-simulation-modes.md) a posé les deux modes : SimulMax, le réalisme maximal et la référence, et Optimix, le temps réel avec un écart **borné et mesuré**. Dans le code, les modes n'existent que dans le bac à sable : cinq crans de précision (`apps/sandbox/src/settings.rs`) règlent l'effort des contacts, le sommeil et la finesse de la casse.

L'audit technique du 22 décembre 2026 (§6) recommande de concrétiser cette distinction dans l'architecture : deux stratégies de simulation sur les mêmes modèles physiques, et non deux moteurs.

Depuis, le moteur a gagné plusieurs approximations, toutes en option : le sommeil partiel, le suivi du bilan d'énergie qui permet de mesurer un écart, et les contacts interactifs.

## Options examinées

- **Deux moteurs** — chacun optimisé pour son usage. Les modèles divergent, et SimulMax ne peut plus servir de référence à Optimix.
- **Un type `Mode` dans le cœur** — `Simulation::new(Mode::Optimix)` fixe d'un coup tous les réglages. C'est simple à appeler, mais cela fige un ensemble de réglages avant qu'un second programme en ait besoin (règle 5), et cela mélange avec le moteur des choix qui reviennent à l'application, comme la finesse de la casse.
- **Un seul moteur, des approximations déclarées une à une** — chaque approximation est une option du moteur, désactivée par défaut, avec un écart mesuré par rapport au calcul par défaut. L'application compose ses modes avec ces options.

## Décision

**Un seul moteur, des approximations déclarées une à une.**

1. **Les valeurs par défaut du moteur sont SimulMax** : contacts exacts (4 000 itérations, recouvrement toléré `1e-9`), pas de sommeil, modèles complets. Un test qui compare un mode au calcul de référence le compare aux valeurs par défaut.
2. **Optimix est une composition d'options**, choisie par l'application. Le moteur ne connaît pas les noms des modes.
3. **Chaque approximation** est :
   - une option nommée, désactivée par défaut (`use_…`, `set_…`) ;
   - décrite dans une fiche (ce qu'elle néglige, ses seuils, ses limites) ;
   - couverte par au moins un test qui mesure son écart avec le calcul par défaut, avec une tolérance écrite ;
   - sans effet sur les empreintes des benchmarks tant qu'elle n'est pas activée.
4. **Les mesures d'écart** s'appuient sur ce qui existe : positions et efforts comparés au calcul sans l'option, bilan d'énergie (`track_energy`), recouvrement maximal et plus forte hausse d'énergie sur un pas, relevés par les benchmarks.
5. Un **type commun** de réglages (profil) ne sera créé que lorsqu'un second programme, outre le bac à sable, devra composer les mêmes modes.

## Inventaire au 22 décembre 2026

| Approximation | Option | Écart mesuré par |
| --- | --- | --- |
| Contacts interactifs | `use_interactive_contacts`, `set_contact_effort` | Aucune énergie créée, recouvrement borné : test sur 8 graines (`benchmarks`), benchmarks |
| Sommeil | `use_sleeping` | Positions à `2 mm` près et appuis à `2 %` près du calcul complet (`tests/sleeping.rs`) |
| Sommeil partiel | `use_partial_sleeping` | Même chose avec un corps qui ne peut pas dormir (`tests/sleeping.rs`) |
| Contact léger | `set_light_touch` | Sans effet sur un corps moins de cent fois plus lourd que la poussée ; réveil au-delà de 1 % du poids ou de 1 cm/s (`tests/sleeping.rs`) |
| Séparation économe (mode éco du jeu, ajoutée le 23 décembre 2026) | `use_economical_separation` | Piles identiques au bit près ; tas de 125 cubes sur 8 graines : aucune énergie créée, recouvrement borné, hauteur moyenne à `1 cm` près (`benchmarks`) |
| Débris à sens unique (mode éco du jeu, ajoutés le 25 décembre 2026) | `set_debris` | Autres corps identiques au bit près (`tests/debris.rs`) ; effondrement comparé dans la [fiche](../../knowledge/physics/mechanics/debris.md) |
| Chocs élastiques groupés bornés (mode éco du jeu : 256 passages au lieu de 4 000, ajoutés le 25 décembre 2026) | `set_elastic_effort` | Éboulis de 100 pièces, 4 départs : aucune énergie créée, recouvrement borné, hauteur moyenne à `2 cm` près (`a_bounded_elastic_effort_keeps_heaps_alike`, bac à sable) |
| Contacts rapides à sous-pas (jeu, à partir de 25 corps éveillés, sauf à la précision maximale ; ajoutés le 27 décembre 2026) | `use_fast_contacts` | Aucune énergie créée, poids d'une pile à `1 %`, hauteur d'un tas à `2 mm`, glissement à `2 %` (`tests/fast_contacts.rs`) ; effondrement différent dans le détail, limites dans la [fiche](../../knowledge/physics/mechanics/contacts.md) |
| Finesse de la casse | `set_detail` (structures) | Fiche des [structures](../../knowledge/physics/mechanics/structures.md) |
| Casse moins fine (mode éco du jeu : 16 morceaux au plus par objet détaché, ajoutée le 25 décembre 2026) | `set_fragments` (structures) | Nombre de morceaux borné, masse conservée, pièces tenues non limitées (`tests/structures.rs`) ; effondrement comparé sur 6 départs dans la fiche des [structures](../../knowledge/physics/mechanics/structures.md) |
| Précision des éléments finis | `with_tolerance` (déformables) | Tests de convergence des déformables |

## Conséquences

- Les crans du bac à sable restent la composition de référence d'Optimix. Le sommeil partiel peut y entrer après validation dans le jeu.
- Le critère d'influence, les niveaux de détail et les budgets de calcul (jalon G2) seront aussi des options du moteur, avec la même exigence de mesure.
- Les sous-pas adaptatifs et la convergence contrôlée, cités par l'audit pour SimulMax, ne sont pas des approximations : ils améliorent le calcul de référence et suivent les règles de [précision numérique](../../rules/numerical-accuracy.md).
- Reste à fixer, comme le demandait l'ADR 0007 : l'**écart admis** entre les deux modes, scénario par scénario.
