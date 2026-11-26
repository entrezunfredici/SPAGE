# Cas de référence de la V0.1

Les chiffres ci-dessous sont calculés à partir de solutions analytiques et de la mise à jour d'Euler semi-implicite. Les seuils s'appliquent aux scénarios indiqués. Les cas de translation et d'entrées invalides sont automatisés dans `crates/physics-dynamics/tests/` et `apps/simulation-cli/tests/`. L'oscillateur est automatisé dans `crates/physics-dynamics/tests/harmonic_oscillator.rs`.

## Conditions communes

Le référentiel est cartésien, avec `+z` vers le haut. Une particule de masse `1 kg` démarre à `t = 0 s` et évolue sans contact ni traînée. La gravité des cas concernés vaut `9.81 m/s²`. Comparer les valeurs en `f64` à l'indice prévu, composante par composante. Pour ces horizons et amplitudes, les marges absolues proposées sont `1e-10 m` en position, `1e-10 m/s` en vitesse et `1e-12 s` en temps. Les marges couvrent les arrondis autour des valeurs attendues. Les écarts de discrétisation verticaux sont vérifiés séparément.

## Mouvement libre

- **Entrées** — force nulle, `r₀ = (1, -2, 3) m`, `v₀ = (-2, 0.5, 4) m/s`, `h = 0.02 s`, `N = 50`.
- **À 1 s** — `r = (-1, -1.5, 7) m` et `v = (-2, 0.5, 4) m/s`. Comparer chaque composante à la solution exacte `r₀ + t v₀` et `v₀`.

## Chute libre et convergence

- **Entrées** — `r₀ = (0, 0, 30) m`, `v₀ = (0, 0, 0) m/s`, `T = 2 s`.
- **Solution continue** — `z(T) = 10.38 m`, `v_z(T) = -19.62 m/s`, position et vitesse horizontales nulles.
- **Contrôle** — vérifier les composantes de vitesse et la position horizontale. Pour la position verticale, comparer l'écart signé `z_num - z(T)` à la valeur de la table, avec la marge d'arrondi.

| Pas `h` (s) | Nombre de pas | Écart vertical signé attendu (m) |
| --- | ---: | ---: |
| 0.02 | 100 | -0.1962 |
| 0.01 | 200 | -0.0981 |
| 0.005 | 400 | -0.04905 |

Vérifier que le rapport entre deux erreurs absolues successives appartient à `[1.99, 2.01]`. Rejouer le cas à `h = 0.01 s` avec `m = 3 kg` pour contrôler que la trajectoire sous gravité seule est indépendante de la masse.

## Projectile et export

- **Entrées** — `r₀ = (1, 2, 10) m`, `v₀ = (4, -3, 5) m/s`, `h = 0.01 s`, `N = 100`.
- **Solution continue à 1 s** — `r = (5, -1, 10.095) m` et `v = (4, -3, -4.81) m/s`.
- **Écart vertical attendu** — `-0.04905 m`, soit `z_num = 10.04595 m`. Appliquer les marges communes aux composantes et au temps.
- **Contrôle CLI** — relire l'en-tête défini dans la [boucle de simulation](../design/simulation-loop.md), puis les 101 lignes de données attendues. Vérifier les indices consécutifs, le temps `n × h`, les conditions initiales à l'indice 0 et le résultat numérique à l'indice 100.

## Oscillateur harmonique

Voir la [fiche](../knowledge/physics/mechanics/harmonic-oscillator.md). Les marges communes ci-dessus ne s'appliquent pas à ce cas.

- **Entrées** — `m = 1 kg`, `k = 4π² N/m` (`ω = 2π rad/s`, période `1 s`), `x₀ = 1 m`, `v₀ = 0 m/s`.
- **Convergence au quart de période** (`t = 0.25 s`, solution continue `x = 0 m`, `v = -2π m/s`) — mesurer `e = √((x - x_ref)² + ((v - v_ref)/ω)²)`.

| Pas `h` (s) | Nombre de pas | Erreur `e` (m) |
| --- | ---: | ---: |
| 0.01 | 25 | 0.031694 |
| 0.005 | 50 | 0.015775 |
| 0.0025 | 100 | 0.007870 |

Chaque erreur est attendue à `1e-6 m` près, et le rapport entre deux erreurs successives dans `[1.95, 2.05]`.

- **Énergie** (`h = 0.01 s`, `10 000` pas) — l'écart relatif maximal `|E - E₀| / E₀` reste inférieur à `0.035` (environ `0.0324` calculé).
- **Grandeur conservée** — sur le même essai, `E - ½ h k x v` varie de moins de `1e-10` en relatif.

Ces valeurs viennent d'un calcul indépendant en Python (flottants double précision) du 26 novembre 2026, fait avant l'implémentation dans le moteur.

## Entrées invalides

Vérifier aux points d'entrée concernés qu'une masse nulle ou négative, un pas nul ou négatif et toute composante physique non finie sont refusés. Vérifier qu'un pas dont le résultat est non fini ne publie aucun nouvel état et conserve l'indice précédent.

Sources des valeurs théoriques dans les fiches [chute libre](../knowledge/physics/mechanics/free-fall.md) et [intégration temporelle](../knowledge/physics/numerical-methods/time-integration.md).
