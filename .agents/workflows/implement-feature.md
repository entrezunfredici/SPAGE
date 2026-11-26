# Implémenter une fonctionnalité

1. Lire le [README](../../README.md), l'[état actuel](../project/current-state.md) et les règles du périmètre touché. Identifier l'entrée normale de la fonctionnalité et le résultat à vérifier.
2. Choisir la modification minimale. Définir la responsabilité de chaque couche, les invariants publics et les erreurs que l'appelant doit pouvoir traiter.
3. Implémenter la fonctionnalité et ses vérifications. Pour un modèle physique, suivre le [workflow dédié](add-physics-model.md).
4. Exécuter le formatage, Clippy et les tests du workspace dès que disponibles. Exercer le CLI si son comportement change.
5. Mettre à jour l'[état actuel](../project/current-state.md). À une étape macro, telle qu'il la définit, mettre aussi à jour les documents généraux et consigner la décision dans un ADR.
6. Résumer le comportement livré, les contrôles réellement exécutés et les limites de la vérification.

Voir les [règles de test](../rules/testing.md) pour les commandes et l'emplacement des tests.
