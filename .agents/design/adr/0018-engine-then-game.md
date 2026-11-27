# ADR 0018 — Un moteur puis un jeu ; premier bac à sable 3D

- **Statut** — accepté
- **Date** — 27 novembre 2026

## Contexte

L'ambition est un jeu à la Minecraft fondé sur la physique. La question : faire directement le jeu, ou un logiciel éditeur comme Unity ? L'auteur a demandé une première interface 3D, à améliorer ensuite, avant les référentiels.

## Options examinées

- **Jeu seul**, moteur et jeu mêlés — rapide au début, difficile à tester et à faire évoluer.
- **Moteur en bibliothèques, puis un jeu qui les utilise** — retenu.
- **Éditeur d'abord** — gros chantier sans besoin vérifié ; à reconsidérer quand écrire les scènes en code deviendra pénible.
- Rendu : `wgpu` et `winit` (retenu, rendu maison) ; moteur de jeu complet existant, qui apporterait son propre monde et son propre ordonnancement face au noyau du projet.

## Décision

1. Le moteur reste sans dépendance à l'affichage ; le jeu est une application.
2. `apps/sandbox` : fenêtre `winit` 0.30, rendu `wgpu` 30 par rastérisation, écrit dans l'application. Pas de crate de rendu tant qu'un second utilisateur n'existe pas.
3. Pas physique fixe (`1/120 s`), indépendant de l'affichage ; au-delà de 3 pas par image, la simulation ralentit.
4. Les conversions `f64` → `f32` se font à la frontière du rendu.
5. Le jeu emploie des **contacts interactifs** (`use_interactive_contacts`) ; le défaut précis du moteur est inchangé.
6. **Construction à la souris** : l'utilisateur choisit la forme (pavé, sphère, cylindre, prisme ou pyramide de 3 à 8 côtés), ses dimensions et sa matière. Le **volume de matière** est calculé et la masse vaut `ρ × V` (bois 600, pierre 2600, acier 7850 kg/m³, valeurs indicatives). L'inventaire est illimité comme en mode créatif, mais la matière posée est comptée pour un futur inventaire limité. Les objets posés sont soumis à la physique.

## Conséquences

Le jalon V0.6 est entamé avant la fin de la V0.4. La compilation, locale et en CI, s'allonge avec les dépendances graphiques. Le choix entre rastérisation et tracé de chemins ([ADR 0005](0005-rendering-and-light.md)) reste ouvert pour le rendu avancé.
