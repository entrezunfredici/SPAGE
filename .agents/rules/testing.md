# Règles de test

1. Tester près du code les opérations de base, les invariants et les entrées invalides.
2. Pour chaque solveur, comparer au moins un scénario à une solution analytique ou à une référence numérique indépendante. Fixer les conditions initiales, le pas, l'instant de comparaison et les tolérances.
3. Lorsque le modèle le permet, répéter la comparaison à plusieurs pas et vérifier l'ordre de convergence attendu. Tester uniquement les lois de conservation qui s'appliquent au système et à la méthode.
4. Vérifier le chemin réel du CLI dès qu'il existe. Un scénario de référence doit couvrir l'exécution complète et la lecture du résultat exporté.

Placer les tests Rust dans le module concerné ou dans le dossier `tests/` de sa crate. Réserver le dossier racine `tests/reference-data/` aux données de référence qui en ont besoin.

Depuis la racine du workspace, exécuter les contrôles suivants dès que le workspace est disponible.

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

Consigner les commandes réellement exécutées et les contrôles restant à faire. Voir les [premiers cas de référence](../validation/reference-cases.md).
