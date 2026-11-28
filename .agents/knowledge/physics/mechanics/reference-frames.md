# Référentiels accélérés ou en rotation

**Objectif.** Exprimer une simulation dans un repère qui accélère ou tourne : plateau, véhicule, objet vu depuis un corps en rotation.

## Équations et unités

`r`, `v`, `a` : position, vitesse, accélération **dans le repère** ; toutes les grandeurs vectorielles sont données dans ses axes.

| Symbole | Grandeur | Unité SI |
| --- | --- | --- |
| `A` | Accélération de l'origine du repère | m/s² |
| `Ω`, `Ω̇` | Vitesse et accélération angulaires du repère | rad/s, rad/s² |
| `ω` | Vitesse angulaire d'un corps relative au repère | rad/s |

```text
a = ΣF/m  - A  - Ω̇ × r  - 2 Ω × v  - Ω × (Ω × r)
          origine  Euler     Coriolis    centrifuge

ω_absolue = ω + Ω
```

## Hypothèses et limites

- Mouvement du repère **imposé** : les corps ne le modifient pas.
- `A` et `Ω̇` constantes dans les axes du repère, `Ω(t) = Ω₀ + Ω̇ t`.
- Les corps fixes et les données des modèles (ancre d'un ressort, gravité) sont fixes **dans le repère**. Une gravité fixe dans l'inertiel mais non parallèle à l'axe de rotation n'est pas représentée.
- Traînée : le fluide est au repos dans le repère.
- Les modèles à masse ajoutée ou à milieu déclaré (poussée, flottaison) sont **refusés** : leur forme dans un tel repère n'est pas établie ici.
- L'énergie mécanique affichée est celle vue du repère ; elle ne se conserve pas en général.
- La crate `physics-structures` calcule les efforts sans forces fictives : ne pas l'employer dans un repère non inertiel.
- Une forme sans propriétés de masse garde une orientation fixe dans le repère.

## Méthode numérique

- **Translation** : les accélérations fictives s'ajoutent à chaque évaluation de l'intégrateur. Avec Verlet vitesse, ordre 2 observé. La force de Coriolis dépend de la vitesse : la conservation propre à Verlet n'est pas garantie. Prendre `|Ω| h ≪ 1`.
- **Rotation d'un corps** : la rotation est calculée dans le repère inertiel aligné avec le repère au début du pas (moment cinétique absolu), puis ramenée dans les axes de la fin par `exp(-Ω(t + h/2) h)`. Sans couple, le résultat égale le calcul inertiel à l'arrondi si l'axe de `Ω` est fixe ; d'ordre 2 sinon. Ce choix est celui du projet, non tiré des sources.
- **Contacts** : ils agissent sur les vitesses relatives au repère. Pendant un pas, les trajectoires sont des droites dans le repère.
- **Bilan d'énergie** : la force fictive du pas y est traitée comme constante.

**Module** — `engine-core` : `frame.rs`, `rotation.rs`. Implémenté. Cas dans les [cas de référence](../../../validation/reference-cases.md).

## Sources

Consultées le 28 novembre 2026.

- S. Widnall, J. Peraire, *16.07 Dynamics*, leçon L8, MIT, 2009 : accélération en repère tournant avec `Ω̇`, éq. 10 ([PDF](https://ocw.mit.edu/courses/16-07-dynamics-fall-2009/1b1825352e94d42461eb576b540b2f23_MIT16_07F09_Lec08.pdf)). Origine commune ; le terme `A` vient de la source suivante.
- MIT, *8.01SC Classical Mechanics*, ch. 31 : référentiel en translation accélérée (éq. 1.13 à 1.15), forces centrifuge et de Coriolis (éq. 1.37 à 1.39), objet au repos sur un plateau tournant, exemple 4 ([PDF](https://ocw.mit.edu/courses/8-01sc-classical-mechanics-fall-2016/mit8_01scs22_chapter31.pdf)).

La somme des deux effets (origine accélérée et repère tournant) n'est pas écrite d'un bloc dans ces sources ; elle est vérifiée par le cas du repère au bout d'un bras tournant.
