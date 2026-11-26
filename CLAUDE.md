# CLAUDE.md — Point d'entrée Claude Code

Les règles communes du dépôt sont dans `AGENTS.md`, importé ci-dessous. Ce fichier ne les duplique pas.

@AGENTS.md

## Avant toute tâche

Lire [l'état actuel](.agents/project/current-state.md), puis les documents du périmètre touché :

| Tâche | Documents |
| --- | --- |
| Code Rust | [Règles Rust](.agents/rules/rust.md), [frontières des couches](.agents/rules/architecture.md), [architecture V0.1](.agents/design/architecture.md) |
| Modèle physique ou intégrateur | [Ajouter un modèle](.agents/workflows/add-physics-model.md), [précision numérique](.agents/rules/numerical-accuracy.md), fiches sous `.agents/knowledge/physics/` |
| Tests | [Règles de test](.agents/rules/testing.md), [cas de référence](.agents/validation/reference-cases.md) |
| Performance | [Règles de performance](.agents/rules/performance.md) |
| Priorités et périmètre | [Vision](.agents/project/vision.md), [feuille de route](.agents/project/roadmap.md), [décisions](.agents/DECISIONS.md) |

L'[index de la documentation](.agents/README.md) couvre le reste.

## À garder en tête

- L'ambition long terme (multiphysique, rendu maison, moteur de jeu) est maintenue. On l'atteint jalon par jalon, sans créer d'avance les modules des jalons suivants.
- Un jalon est terminé quand ses critères de sortie sont vérifiés par des commandes réellement exécutées.
- La documentation suit le code : ne pas ajouter de document sans besoin présent.
- Étape micro : mettre à jour seulement l'état actuel. La documentation générale attend une étape macro (règle 10 d'`AGENTS.md`).
