# Neutrons et fission

Modules : crate `physics-neutronics` ; `apps/sandbox/src/scene/nuclear.rs`. Décision : [ADR 0057](../../../design/adr/0057-neutron-flux-fission-plasmas.md).

## Phénomène

Un neutron qui fend un noyau lourd libère environ 200 MeV et deux à trois neutrons. Si, en moyenne, un neutron de chaque fission en provoque une autre (`k = 1`), la réaction s'entretient. Les neutrons sont suivis comme un **flux**, pas un par un.

## Équations

- Diffusion à deux groupes (rapide `1`, lent `2`) : `−∇·D∇φ₁ + Σr₁ φ₁ = χ₁ F / k`, `−∇·D∇φ₂ + Σr₂ φ₂ = χ₂ F / k + Σ₁→₂ φ₁`, `F = Σ νΣf φ`, `D = 1/(3 Σt)`.
- Au vide : courant partiel de Marshak, `J⁺ = φ/4 + J/2`. Ce qui sort d'une face file en ligne droite (cosinus, 32 directions) et rentre dans le premier **autre** bloc rencontré.
- Uranium naturel en morceaux : capture aux résonances `I = 2,95 + 25,8 √(S/M)` barns (`S/M` en cm²/g), répartie sur le ralentissement ; fission rapide `ε = 1,03`.
- Creux du flux lent dans une bille de rayon `R` : ses sections thermiques sont divisées par `F = (x²/3) / (x coth x − 1)`, `x = R √(Σa/D)` (`F` ≈ 1,4 pour une bille de 6 cm).
- Iode et xénon 135 : `dI/dt = γ_I F − λ_I I`, `dX/dt = γ_X F + λ_I I − (λ_X + σ_X φ) X`, réactivité prise `σ_X X (φ/F) / ν`.
- Activation : noyaux produits `= Φ σ N` (`Φ` fluence du groupe lent), sections à 2200 m/s.
- Cinétique ponctuelle : `dn/dt = (ρ−β) n/Λ + Σ λᵢCᵢ + S`, `dCᵢ/dt = βᵢ n/Λ − λᵢCᵢ`, `ρ = (k−1)/k`.
- Effet de température d'un métal : `Δρ = −4 α L ΔT` (`α` dilatation linéaire, `L = 1 − k/k∞` part qui fuit). Cœur à eau : `−1,5·10⁻⁴ /K`.
- Chaleur résiduelle (Way et Wigner) : `P = 0,0132 E t^−1,2`.

## Méthode numérique

Grille de cubes (20 mailles au plus par axe pour les pièces), itérations de la puissance, surrelaxation. Les faces vers le vide d'un corps rond sont pondérées par `|n_face · n_surface|`. La masse d'une pièce fissile est conservée en corrigeant sa densité. Cinétique implicite ; au-delà du prompt critique le pas est coupé et la dilatation suit avec le temps que met le son à traverser la pièce. Le flux est recalculé quand la géométrie change (au plus tous les 30 pas).

## Données

- Jeux à deux groupes de l'uranium 235, du plutonium 239, du cœur à eau et de l'eau : Sood, Forster et Parsons, *Analytical Benchmark Test Set for Criticality Code Verification* (LA-13511 ; LA-UR-01-3082).
- Autres matières : **estimées** à partir des sections thermiques de la table de Sears (NIST NCNR) et du ralentissement par chocs élastiques.
- Six groupes retardés de Keepin, repris d'une thèse (arXiv 2101.09338, tableau E.1).
- Facteurs de Westcott de l'U 235 à 293,6 K (fission 0,977, capture 0,991) : Pritychenko et Mughabghab, arXiv 1208.2879.
- Graphite : AGOT, 4,97 mb (Wikipedia « Nuclear graphite », d'après Fermi).
- Sections de retrait des neutrons rapides : Chapman et Storrs, table 1 du rapport ANL-6443 ; eau 0,103 cm⁻¹ ; béton ordinaire 0,085 cm⁻¹ (même rapport). Verre : pris comme le béton. Éléments non mesurés : interpolés en `Z`.
- Dose des neutrons : CIPR 74, 416 (1 MeV) et 10,6 pSv·cm² (thermiques), table 4 d'un rapport du CERN (OSTI 20061540).
- Sections thermiques de Na, Al, Mn (NIST NCNR), Co et Au (Wikipedia « Neutron cross section ») ; rendements en iode et xénon (Wikipedia « Xenon-135 »).
- Intégrale de résonance du métal : Hellstrand, telle que reprise par le rapport AE-77 (lu par un résumé de recherche, pas l'original).
- Xénon 135 : demi-vies et section de Wikipedia (« Xenon-135 »). Décroissance des produits d'activation : AIEA (table de la radioactivité).
- `β` et la forme de Way-Wigner concordent avec Wikipedia (« Delayed neutron », « Decay heat », celle-ci valable à partir de 10 s).
- **Rappelés de mémoire, non relus** : `ε`, effets de température des deux réacteurs, dilatations.

## Dans le bac à sable

- Matières fissiles : `URANIUM ENRICHI` (93 %) et `PLUTONIUM`, à partir de 0,5 kg au total. `URANIUM` (naturel) seul n'entretient pas la réaction ; posé près d'elles, il capture et fissionne un peu.
- Des blocs fissiles séparés par du vide se renforcent.
- Sodium, aluminium, manganèse, cobalt, or et aciers deviennent radioactifs sous les neutrons lents (Na 24, Al 28, Mn 56, Co 60, Au 198) et rejoignent les sources de la [radioactivité](radioactivity.md).
- Les autres pièces à moins de 12 cm et l'eau des bassins réfléchissent ou absorbent ; `CADMIUM` et `CARBURE DE BORE` arrêtent.
- La puissance chauffe les pièces. Au-delà de l'ébullition du métal : accident, les pièces fissiles disparaissent dans une explosion.
- La dose au joueur compte les neutrons qui fuient et les photons prompts (7 MeV par fission).
- Scène `reacteur` : cube de 20 cm d'uranium dans l'eau, neuf barres de cadmium ; flèches gauche et droite pour les barres, haut et bas pour le temps. Barres enfoncées `k = 0,948`, sorties `1,012` ; la puissance monte puis l'eau chaude la retient.
- Scène `chicago` : billes d'uranium naturel de 6 cm, une pour 60 fois leur volume, dans du graphite AGOT ; cœur de 2,6 m, cinq barres, derrière 1,5 m de béton. `k` de 0,930 à 1,013.
- Les deux réacteurs accumulent leur xénon ; temps jusqu'à une heure par seconde.
- Effets d'une dose : voir [radioactivité](radioactivity.md).

## Hypothèses et limites

- La diffusion approche le transport : faux de quelques pour cent sur un grand cœur à eau, d'environ 5 % sur une petite sphère de métal (`k` trop bas).
- Le couplage à travers le vide suit les mailles de la grille et 32 directions : ordre de grandeur, non comparé à un calcul de transport. Un corps creux ne se voit pas lui-même.
- Le groupe lent des métaux est à spectre rapide : un assemblage métal et modérateur est mal décrit.
- Uranium naturel : creux de flux en diffusion, ni impuretés du métal, ni surplus d'absorption du modérateur. `k∞` = 1,126, à comparer aux 1,07 à 1,1 des réseaux réels (chiffres **rappelés de mémoire**). La scène `chicago` est à son échelle, ce n'est pas la géométrie de 1942.
- Pas de samarium ni d'épuisement du combustible. La vapeur d'un réacteur n'est pas suivie (l'eau reste à 373 K).
- Activation par le groupe lent seulement (rapide pour un métal nu), pièces à moins de 12 cm du combustible ; rien dans les scènes `reacteur`, `chicago` et `fusion`.
- Aucune arme : ni implosion, ni calcul de rendement.
- Ce n'est pas un code de sûreté-criticité.

## Vérification

`cargo test -p physics-neutronics` :

| Cas | Référence | Résultat ou tolérance |
| --- | --- | --- |
| `k∞` des trois milieux | LA-13511 | `1e-5` |
| Sphère critique à eau (16,05 cm) | `k = 1` | 1,0016 |
| Sphère critique de plutonium (5,23 cm) | `k = 1` | 0,949 |
| Période d'une petite réactivité | équation de Nordheim | 2 % |
| Saut prompt, source sous-critique | `β/(β−ρ)`, `S/(−ρ)` | 5 %, 1 % |
| Deux cubes de plutonium | plus proches, plus réactifs | 0,700 à 1 cm, 0,632 à 6 cm, 0,611 à 60 cm |
| Billes d'uranium naturel et graphite | multiplient ; en poussière, non | `k∞` 1,126 et 0,45 |
| Xénon | équilibre analytique, pic après arrêt | 1 % |

Bac à sable (`nuclear::tests`) : plutonium de 8 cm sage, de 14 cm en accident ; uranium naturel ; barres des deux réacteurs ; or activé par un accident. Coût d'un calcul de flux (release, `flux_cost`) : 5 ms pour une boule, 26 et 37 ms pour les réacteurs, seulement quand la géométrie ou les barres changent.
