# État actuel

Relevé du 26 novembre 2026. La V0.1 headless est implémentée et testée en local.

| Élément | État constaté |
| --- | --- |
| Documentation | README, `AGENTS.md`, `CLAUDE.md` et la base `.agents` présents |
| Git | Aucun commit |
| Outils | Rust 1.100.0 (`x86_64-pc-windows-msvc`), fixé par `rust-toolchain.toml`, avec rustfmt et Clippy |
| Workspace | `crates/physics-dynamics` et `apps/simulation-cli`, dépendance `glam` 0.34.3 |
| Moteur | Particule, gravité uniforme, Euler semi-implicite à pas fixe, validation des entrées et des pas |
| CLI | Scénarios `free-motion`, `free-fall`, `projectile`, export CSV. Conditions initiales fixées par scénario ; `--dt`, `--steps`, `--mass` et `--out` réglables |
| Validation | Le 26 novembre 2026, sous Windows : `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets --locked -- -D warnings` et `cargo test --workspace --locked` réussis (11 tests) |
| Intégration continue | `.github/workflows/ci.yml` écrit pour Linux et Windows, **jamais exécuté** |
| Non fait | Oscillateur harmonique (V0.2), benchmarks |

La prochaine étape est de commiter et pousser pour exécuter l'intégration continue, ce qui clôt la V0.0 de la [feuille de route](roadmap.md), puis d'ouvrir la V0.2.
