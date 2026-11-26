# Règles Rust

- Suivre la toolchain du projet lorsqu'elle est définie. Formater avec rustfmt et traiter les avertissements Clippy sur les cibles du workspace.
- Représenter les grandeurs physiques par des types distincts ([ADR 0006](../design/adr/0006-central-engine.md)). Utiliser `f64` pour leurs valeurs. Documenter les unités d'une API et rendre explicite toute conversion de précision.
- Exposer le minimum d'API nécessaire. Préférer des structures de données et des fonctions concrètes. Documenter les unités, les invariants et les erreurs sur les points d'entrée publics.
- Retourner des erreurs explicites pour les entrées utilisateur invalides. Contrôler aux frontières les masses strictement positives, les pas strictement positifs et la finitude des valeurs physiques.
- Justifier les dépendances par un besoin présent du projet. Évaluer leur impact sur la compilation et sur la séparation des couches.
- Pour résoudre un problème d'emprunt, revoir la durée de vie et le propriétaire des données avant d'ajouter un clonage, une allocation ou un accès partagé. Tout usage de `unsafe` exige une décision explicite, un contrat de sûreté audité et des tests adaptés.

Voir les [frontières des couches](architecture.md) et les [règles de précision](numerical-accuracy.md).
