# Frontières des couches

- Maintenir un graphe de dépendances à sens unique. Les types fondamentaux servent aux couches physiques et au noyau. L'application assemble ces couches.
- Garder les solveurs indépendants du CLI, des fichiers, des fenêtres et des API GPU. Les crates de physique et de simulation restent utilisables en headless.
- Donner un seul propriétaire à l'état mutable. Le noyau valide et orchestre les pas. Le solveur calcule l'évolution physique. Le CLI interprète les paramètres et écrit les résultats.
- Faire évoluer les interfaces à partir d'un usage concret. Ajouter un trait, une crate ou un format d'échange quand il résout un besoin identifié.
- Faire consommer au rendu des instantanés de simulation. Les entrées interactives passent par l'application et le noyau.

La répartition proposée figure dans le [design V0.1](../design/architecture.md), qui définit aussi le « noyau ». Ces frontières peuvent d'abord être des modules avant de devenir des crates ([ADR 0003](../design/adr/0003-start-with-two-crates.md)). Une modification durable des frontières est à documenter dans un ADR.
