# Plasmas et fusion thermonucléaire

Modules : crate `physics-plasma` ; `apps/sandbox/src/scene/plasma.rs`. Décision : [ADR 0057](../../../design/adr/0057-neutron-flux-fission-plasmas.md).

## Phénomène

Un gaz assez chaud s'ionise : électrons et ions libres, sensibles aux champs. Au-delà de dizaines de millions de kelvins, des noyaux légers fusionnent.

## Équations (SI, `T` en eV)

- Debye `λD = √(ε₀T/(ne))` ; fréquence de plasma `√(ne²/ε₀mₑ)/2π` ; giration `qB/m` ; rayon `√(eT/m)/(qB/m)`.
- Logarithme coulombien, résistivité de Spitzer `1,03·10⁻⁴ Z lnΛ T^−3/2 Ω·m`, freinage `1,69·10⁻³⁸ nₑ√T ΣZ²n_Z W/m³`.
- Saha : `nₑ n_{z+1}/n_z = 6,037·10²⁷ T^{3/2} e^{−χ/T}` (poids statistiques pris égaux).
- Claquage de Paschen dans l'air.
- Réactivités `⟨σv⟩` de Bosch et Hale (D-T, D-D deux voies, D-³He), 0,2 à 100 keV. Énergies tirées des masses atomiques.
- Tokamak à zéro dimension : `dW/dt = P_charges + P_ohm + P_ext − P_frein − W/τE`, `W = 3nkTV` ; `τE` IPB98(y,2) ; limites de Greenwald et de Troyon (`β_N ≤ 2,8`).

## Plasma simulé

Méthode « particle-in-cell » à une dimension, électrostatique et périodique (Birdsall et Langdon) : électrons devant des ions immobiles, charge répartie sur 64 mailles, `dE/dx = 1 − n`, saute-mouton. Unités : temps en `1/ω_p`. Scène `instabilite` : 4000 électrons dessinés dans le plan position-vitesse ; deux faisceaux croisés, plasma froid écarté, faisceaux trop rapides.

## Sources

- *NRL Plasma Formulary*, édition 2019 (J. D. Huba, Naval Research Laboratory) : longueurs, fréquences, résistivité, freinage, Saha.
- Bosch et Hale, *Nuclear Fusion* 32 (1992) 611 ; coefficients et table de contrôle repris du rapport UWFDM-1268 (université du Wisconsin).
- IPB98(y,2) : coefficients retrouvés par une recherche (entre autres arXiv physics/0410263).
- **Rappelés de mémoire, non relus** : coefficients de Townsend de l'air, valeurs des plasmas de la scène (ordres de grandeur). Vérifiés depuis : limite de Greenwald (recherche), limite de Troyon `β_N = 2,8` (Wikipedia « Plasma beta »), énergies d'ionisation (NIST, et Wikipedia pour les secondes).

## Dans le bac à sable

- `fusion` : machine proche d'ITER (flèches gauche et droite pour la machine et le combustible, haut et bas pour la densité). Gain autour de 10 en D-T à 50 MW ; trop dense ou trop peu de champ : disjonction. Le joueur est derrière 3 m de béton.
- `plasma` : huit plasmas, de la flamme au tokamak (gauche et droite), température réglable (haut et bas). Ici les boules illustrent ; les particules simulées sont dans `instabilite`.

## Hypothèses et limites

- Le calcul particulaire est à une dimension, sans champ magnétique ni collisions. Pas de magnétohydrodynamique ni de profils. Pas d'arc ni d'éclair simulé entre les pièces.
- Saha suppose l'équilibre : elle ne vaut ni pour un néon ni pour un gaz très dilué, dont la densité d'électrons est alors imposée.
- Tokamak : ni cendres d'hélium, ni combustible consommé, ni rayonnement synchrotron, ni impuretés.
- Ni confinement inertiel, ni arme.

## Vérification

`cargo test -p physics-plasma` : réactivités contre la table publiée (3 %) ; énergies des réactions ; fréquences et longueurs du formulaire ; ionisation de l'hydrogène ; minimum de Paschen ; machine proche d'ITER (`τE ≈ 3,7 s`, gain entre 5 et 20) ; disjonctions ; plasma froid à `ω_p` (1 %) ; deux faisceaux au taux `ω_p/√8` (8 %) et énergie conservée (2 %). Bac à sable : `plasma::tests`.
