# ADR 0057 — Neutrons en flux, fission, fusion et plasmas

Date : 30 décembre 2026. Statut : accepté (demande du responsable), implémenté.

## Problème

Le responsable a demandé de corriger les limites de la radioprotection, puis les neutrons en flux, la fission, la fusion thermonucléaire et les plasmas.

## Décisions

- **Flux, pas particules** : diffusion à deux groupes sur grille et cinétique ponctuelle. Un tirage neutron par neutron serait plus juste et trop lent en jeu.
- **La criticité vient des matières**, comme la radioactivité ([ADR 0055](0055-radioactivity-from-materials.md)) : masse, forme et voisinage des pièces posées.
- **Fusion et plasmas en bilans et grandeurs**, sans simulation spatiale : deux scènes autonomes.
- **Rayonnement diffusé** : facteurs d'accumulation calculés par notre propre tirage de photons (Klein-Nishina), table `buildup.rs` générée par un essai ignoré.
- Réacteurs, accidents et plasmas confinés seulement : aucune modélisation d'arme.

## Conséquences

Deux crates sans dépendance au moteur, `physics-neutronics` et `physics-plasma`. Trois matières : `URANIUM ENRICHI`, `GRAPHITE`, `CARBURE DE BORE`. Le joueur reçoit une dose (Sv) affichée avec son effet, qui ne change pas le jeu. Limites : voir les fiches [neutrons](../../knowledge/physics/nuclear/neutronics.md) et [plasmas](../../knowledge/physics/plasma/plasmas-and-fusion.md).

## Suite, le même jour

Le responsable a demandé de corriger les limites. Ajouts, qui remplacent ce que dit plus haut la phrase sur la dose et la simulation spatiale : couplage des blocs à travers le vide, uranium naturel en morceaux et scène `chicago`, xénon, activation des pièces, dose qui ralentit le joueur, plasma à particules (scène `instabilite`), mesure de la dose répartie sur les pas, écran allégé dans les scènes qui se regardent. Le générateur de la table des noyaux est dans `crates/physics-radioactivity/tools/gen.py`.

Puis, sur les imperfections restantes : graphite AGOT et creux du flux thermique dans les billes d'uranium à la place du bore ajouté, sections de retrait mesurées par élément, et syndrome d'irradiation étalé dans le temps (le ralentissement n'est plus immédiat). Le temps du corps suit l'accélération de la scène, mais pas la dose reçue : accélérer fait avancer la maladie sans irradier davantage.
