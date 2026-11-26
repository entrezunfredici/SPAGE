# Historique du projet

## 26 novembre 2026

- La base de conception a été documentée dans `.agents`. Elle couvre les responsabilités de la V0.1, la boucle à pas fixe et les premiers scénarios analytiques.
- Les choix déjà exprimés dans le README ont été formalisés dans les ADR [Rust](../design/adr/0001-rust.md) et [headless d'abord](../design/adr/0002-headless-first.md). La date correspond à leur formalisation.
- L'ambition long terme est confirmée, avec un développement progressif. La feuille de route est découpée en jalons avec critères de sortie, et le démarrage se fait avec deux crates ([ADR 0003](../design/adr/0003-start-with-two-crates.md)).
- V0.1 headless implémentée : translation à pas fixe, CLI et export CSV. Les cas de référence de translation passent en local.
- V0.0 et V0.1 closes après une exécution réussie de l'intégration continue.
- Moteur central `engine-core`, grandeurs typées, lois par traits ([ADR 0006](../design/adr/0006-central-engine.md)). Ressort et oscillateur harmonique vérifiés.
- Principe des référentiels et des modes SimulMax et Optimix accepté ([ADR 0007](../design/adr/0007-reference-frames-and-simulation-modes.md)).
- Critère d'influence précisé pour Optimix et jalons G1 (N corps) et G2 (Optimix) ajoutés à la feuille de route.

Ajouter ici les jalons et enseignements qui restent utiles à la compréhension du projet. Git conserve le détail des changements.
