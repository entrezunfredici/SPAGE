//! Solide déformable : énergie, forces et équilibre statique.

use glam::DVec3;

use crate::contact::{self, Gap, PenaltyContact, Sample};
use engine_core::Compute;

use crate::direct::Envelope;
use crate::element::{self, Element, Incidence, Pattern};
use crate::quadratic::{self, Quadratic};
use crate::{DeformableError, Material, TetMesh};

/// Schéma d'intégration en temps (implicite, résolu par Newton).
///
/// - [`Scheme::BackwardEuler`] : ordre 1, très robuste, **amortit** les
///   vibrations (dissipation numérique).
/// - [`Scheme::Trapezoidal`] : Newmark `β = 1/4`, `γ = 1/2`, ordre 2 ; conserve
///   l'énergie d'une vibration élastique linéaire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Scheme {
    /// Euler implicite (Sifakis et Barbič 2012, §4.4).
    BackwardEuler,
    /// Règle des trapèzes (Newmark `β = 1/4`, `γ = 1/2`).
    Trapezoidal,
}

/// État dynamique : positions (m) et vitesses (m/s) de chaque sommet.
#[derive(Debug, Clone, PartialEq)]
pub struct State {
    /// Positions (m).
    pub positions: Vec<DVec3>,
    /// Vitesses (m/s).
    pub velocities: Vec<DVec3>,
}

/// Solide : maillage, matériau et données précalculées.
#[derive(Debug, Clone)]
pub struct Solid {
    pub(crate) mesh: TetMesh,
    pub(crate) material: Material,
    pub(crate) elements: Vec<Element>,
    /// Éléments de chaque sommet (assemblage parallèle, mêmes bits qu'en série).
    pub(crate) incidence: Incidence,
    /// Place des blocs de la rigidité assemblée.
    pub(crate) pattern: Pattern,
    /// Factorisation directe des systèmes de Newton, si elle est bon marché pour
    /// ce maillage ; sinon gradient conjugué (voir `direct.rs`).
    pub(crate) direct: Option<Envelope>,
    /// Éléments quadratiques à 10 nœuds, s'il y en a ([`Self::quadratic`]) : la
    /// mécanique les utilise ; `elements` est alors leur subdivision linéaire,
    /// qui sert aux masses, à la chaleur et aux contacts.
    pub(crate) quadratic: Option<Quadratic>,
    /// Politique de calcul parallèle (par défaut tous les cœurs).
    pub(crate) compute: Compute,
    /// Masse concentrée en chaque sommet (kg) : `ρ W / 4` par élément.
    pub(crate) masses: Vec<f64>,
    /// Amortissement de Rayleigh `C = α M + β K` : `(α, β)`.
    pub(crate) damping: (f64, f64),
    /// Précision de Newton (pas relatif à la taille) et du gradient conjugué
    /// (résidu relatif, au carré) : voir [`Self::with_tolerance`].
    pub(crate) tolerance: (f64, f64),
    /// Points d'échantillonnage des faces de bord, pour le contact des faces.
    pub(crate) samples: Vec<Sample>,
    /// Raideur de pénalité des faces (N/m³ : pression par mètre de pénétration).
    pub(crate) face_stiffness: f64,
    /// Largeur du lissage de la pénalité (m) : voir `PENALTY_SMOOTHING`.
    pub(crate) face_smoothing: f64,
    /// `max |K_ii| / m_i` au repos (1/s²), calculé à la première demande : voir
    /// [`Self::friction_in_the_solve`].
    pub(crate) stiffness_per_mass: std::sync::OnceLock<f64>,
}

/// Pas de Newton (relatif à la taille) sous lequel un pas qui ne diminue plus est
/// du bruit d'arrondi, pas de la non-convergence.
const NOISE_STEP: f64 = 1e-9;

/// Préconditionneur de Jacobi du gradient conjugué.
const PRECONDITION: bool = true;

/// Itérations de Newton au plus par pas de temps.
const STEP_NEWTON_LIMIT: usize = 30;
/// Précision relative du résidu de Newton.
const NEWTON_TOLERANCE: f64 = 1e-11;
/// Pas de Newton, relatif à la taille du solide, sous lequel on s'arrête.
const STEP_TOLERANCE: f64 = 1e-13;
/// Résidu relatif au carré du gradient conjugué.
const CG_TOLERANCE: f64 = 1e-26;
/// Itérations de Newton au plus.
const NEWTON_LIMIT: usize = 60;

impl Solid {
    /// Solide de `mesh` en `material`.
    pub fn new(mesh: TetMesh, material: Material) -> Self {
        let elements = element::elements(&mesh);
        let incidence = Incidence::new(&elements, mesh.rest.len());
        let pattern = Pattern::new(&elements, &incidence);
        let direct = Envelope::new(&pattern);
        let mut masses = vec![0.0; mesh.rest.len()];
        for e in &elements {
            for &n in &e.nodes {
                masses[n] += material.density() * e.volume / 4.0;
            }
        }
        let (samples, face_stiffness) = contact::face_samples(&mesh, material.young());
        let face_smoothing = contact::face_smoothing(&samples);
        Self {
            mesh,
            material,
            elements,
            incidence,
            pattern,
            direct,
            quadratic: None,
            compute: Compute::new(),
            masses,
            damping: (0.0, 0.0),
            tolerance: (STEP_TOLERANCE, CG_TOLERANCE),
            samples,
            face_stiffness,
            face_smoothing,
            stiffness_per_mass: std::sync::OnceLock::new(),
        }
    }

    /// Solide de `mesh` en `material`, en **tétraèdres quadratiques** à 10 nœuds
    /// (voir `quadratic.rs`) : chaque arête reçoit un nœud en son milieu, ajouté
    /// après les sommets de `mesh` (dont les indices ne changent pas). Bien plus
    /// juste en flexion que les tétraèdres linéaires à maillage égal. Masses,
    /// chaleur et contacts utilisent la subdivision de chaque élément en 8
    /// tétraèdres linéaires, sur les mêmes nœuds ; la chaleur produite par la
    /// déformation ([`Self::mechanical_heat`]) se calcule aux points de quadrature.
    pub fn quadratic(mesh: TetMesh, material: Material) -> Result<Self, DeformableError> {
        let (refined, nodes) = quadratic::refine(&mesh)?;
        let mut solid = Self::new(refined, material);
        let elements = Quadratic::new(&solid.mesh.rest, nodes);
        solid.pattern = elements.pattern().clone();
        solid.direct = Envelope::new(&solid.pattern);
        solid.quadratic = Some(elements);
        Ok(solid)
    }

    /// Positions de repos des nœuds (m), nœuds de milieu d'arête compris.
    pub fn rest(&self) -> &[DVec3] {
        &self.mesh.rest
    }

    /// Forces élastiques dans `out` ; rend les rotations (une par élément
    /// linéaire, quatre par élément quadratique).
    fn elastic_forces(
        &self,
        x: &[DVec3],
        out: &mut [DVec3],
    ) -> Result<Vec<glam::DMat3>, DeformableError> {
        match &self.quadratic {
            Some(q) => q.forces(&self.elements, &self.compute, &self.material, x, out),
            None => element::forces(
                &self.elements,
                &self.incidence,
                &self.compute,
                &self.material,
                x,
                out,
            ),
        }
    }

    /// `out = K delta` à rotations fixées.
    fn elastic_apply(&self, rotations: &[glam::DMat3], delta: &[DVec3], out: &mut [DVec3]) {
        match &self.quadratic {
            Some(q) => q.stiffness_apply(
                &self.elements,
                &self.compute,
                &self.material,
                rotations,
                delta,
                out,
            ),
            None => element::stiffness_apply(
                &self.elements,
                &self.incidence,
                &self.compute,
                &self.material,
                rotations,
                delta,
                out,
                &mut Vec::new(),
            ),
        }
    }

    /// Blocs de `K` à rotations fixées, à la place de `self.pattern`.
    fn elastic_blocks(&self, rotations: &[glam::DMat3]) -> Vec<glam::DMat3> {
        match &self.quadratic {
            Some(q) => q.assemble(&self.elements, &self.compute, &self.material, rotations),
            None => self.pattern.assemble(
                &self.elements,
                &self.incidence,
                &self.compute,
                &self.material,
                rotations,
            ),
        }
    }

    /// Faut-il résoudre le frottement dans la réponse du solide (ADR 0026) ? Seulement si
    /// le maillage a une factorisation directe **et** si la raideur domine l'inertie d'un
    /// sommet : `h² max(K_ii / m_i) / c > 1` (`c = 1` en Euler implicite, `4` en trapèzes).
    /// Sous ce seuil, la masse du sommet borne bien l'impulsion et la correction de vitesse
    /// par sommet est juste (mousse du bac à sable) ; au-dessus, elle sous-estime le
    /// frottement et la réponse du solide doit entrer dans le calcul.
    pub(crate) fn friction_in_the_solve(&self, time_step: f64, scheme: Scheme) -> bool {
        if self.direct.is_none() {
            return false;
        }
        let rate = *self.stiffness_per_mass.get_or_init(|| {
            let rotations = vec![glam::DMat3::IDENTITY; self.elements.len()];
            let mut diagonal = vec![DVec3::ZERO; self.masses.len()];
            self.elastic_diagonal(&rotations, &mut diagonal);
            diagonal
                .iter()
                .zip(&self.masses)
                .map(|(k, m)| k.abs().max_element() / m)
                .fold(0.0, f64::max)
        });
        let coefficient = match scheme {
            Scheme::BackwardEuler => 1.0,
            Scheme::Trapezoidal => 4.0,
        };
        rate * time_step * time_step / coefficient > 1.0
    }

    /// Diagonale de `K` à rotations fixées.
    fn elastic_diagonal(&self, rotations: &[glam::DMat3], out: &mut [DVec3]) {
        match &self.quadratic {
            Some(q) => q.stiffness_diagonal(
                &self.elements,
                &self.compute,
                &self.material,
                rotations,
                out,
            ),
            None => element::stiffness_diagonal(
                &self.elements,
                &self.incidence,
                &self.compute,
                &self.material,
                rotations,
                out,
            ),
        }
    }

    /// Projection de chaque sommet, comme dans `step_constrained` : `P = D − u uᵀ`, `D` les
    /// axes libres (hors `fixed`), `u` la normale tenue restreinte à ces axes, normée.
    fn step_projections(
        &self,
        fixed: &[(usize, [bool; 3])],
        normals: &[Option<(DVec3, f64)>],
    ) -> Vec<glam::DMat3> {
        let n = self.mesh.rest.len();
        let mut free = vec![[true; 3]; n];
        for &(node, mask) in fixed {
            for axis in 0..3 {
                free[node][axis] &= !mask[axis];
            }
        }
        (0..n)
            .map(|i| {
                let mask = DVec3::new(
                    f64::from(u8::from(free[i][0])),
                    f64::from(u8::from(free[i][1])),
                    f64::from(u8::from(free[i][2])),
                );
                let mut p = glam::DMat3::from_diagonal(mask);
                if let Some(Some((nrm, _))) = normals.get(i) {
                    let along = *nrm * mask;
                    let length = along.length();
                    if length > 1e-12 {
                        let u = along / length;
                        p -= glam::DMat3::from_cols(u * u.x, u * u.y, u * u.z);
                    }
                }
                p
            })
            .collect()
    }

    /// Réponse du pas à des forces (frottement dans la résolution, ADR 0026) : factorise
    /// `P A P` avec `A = mass_shift M + stiff_shift K` (rigidité tangente du pas, sans la
    /// pénalité des faces), `P` les projections des sommets (axes bloqués, normales tenues).
    /// `None` si le maillage n'a pas de factorisation directe.
    pub(crate) fn compliance(
        &self,
        positions: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        normals: &[Option<(DVec3, f64)>],
    ) -> Result<Option<Compliance<'_>>, DeformableError> {
        let Some(envelope) = &self.direct else {
            return Ok(None);
        };
        let projections = self.step_projections(fixed, normals);
        let h = time_step;
        let (coefficient, rate, reaction_time) = match scheme {
            Scheme::BackwardEuler => (1.0, 1.0 / h, h),
            Scheme::Trapezoidal => (4.0, 2.0 / h, 0.5 * h),
        };
        let (alpha, beta) = self.damping;
        let mass_shift = coefficient / (h * h) + alpha * rate;
        let stiff_shift = 1.0 + beta * rate;
        let mut scratch = vec![DVec3::ZERO; positions.len()];
        let rotations = self.elastic_forces(positions, &mut scratch)?;
        let blocks = self.elastic_blocks(&rotations);
        let values = envelope.factorize(
            &self.pattern,
            &blocks,
            &self.masses,
            (mass_shift, stiff_shift),
            &[],
            &projections,
        )?;
        Ok(Some(Compliance {
            envelope,
            values,
            projections,
            rate,
            reaction_time,
        }))
    }

    /// Raideur de pénalité du contact des faces `kappa` (N/m³), `0` pour le
    /// désactiver. Par défaut `10 E / h` (`h` : taille moyenne des faces de bord),
    /// valeur de départ à calibrer (voir la fiche).
    pub fn with_face_stiffness(mut self, kappa: f64) -> Result<Self, DeformableError> {
        if !(kappa.is_finite() && kappa >= 0.0) {
            return Err(DeformableError::InvalidInput("raideur des faces ≥ 0"));
        }
        self.face_stiffness = kappa;
        Ok(self)
    }

    /// Politique de calcul parallèle ([`Compute::new`] par défaut : tous les
    /// cœurs ; [`Compute::serial`] pour les mesures de référence). Les résultats
    /// ne dépendent pas du nombre de fils.
    pub fn with_compute(mut self, compute: Compute) -> Self {
        self.compute = compute;
        self
    }

    /// Précision des pas de temps : `newton` (pas de Newton relatif à la taille du
    /// solide sous lequel on s'arrête, `1e-13` par défaut) et `cg` (résidu relatif
    /// **au carré** du gradient conjugué, `1e-26` par défaut). Les relâcher
    /// (`1e-9` et `1e-18`) divise le temps de calcul par `~2` pour un pas
    /// qui reste précis à `~1e-9` : pour le temps réel, pas pour les validations.
    /// `cg` ne sert pas quand le maillage est assez petit pour une factorisation
    /// directe (voir `direct.rs`), exacte à l'arrondi près.
    pub fn with_tolerance(mut self, newton: f64, cg: f64) -> Result<Self, DeformableError> {
        if !(newton.is_finite() && newton > 0.0 && cg.is_finite() && cg > 0.0) {
            return Err(DeformableError::InvalidInput("précision : valeurs > 0"));
        }
        self.tolerance = (newton, cg);
        Ok(self)
    }

    /// Amortissement de Rayleigh `C = α M + β K` (Bathe, *Finite Element
    /// Procedures*, § 9.3.3) : `alpha` (1/s) freine tout mouvement, y compris
    /// rigide ; `beta` (s) freine les déformations (`K` est la rigidité à
    /// rotations gelées, donc un mouvement rigide n'est pas freiné). Un mode de
    /// pulsation `ω` a le taux d'amortissement `ζ = ½ (α/ω + β ω)`.
    pub fn with_damping(mut self, alpha: f64, beta: f64) -> Result<Self, DeformableError> {
        if !(alpha.is_finite() && alpha >= 0.0 && beta.is_finite() && beta >= 0.0) {
            return Err(DeformableError::InvalidInput(
                "amortissement : α et β finis, ≥ 0",
            ));
        }
        self.damping = (alpha, beta);
        Ok(self)
    }

    /// Maillage au repos.
    pub fn mesh(&self) -> &TetMesh {
        &self.mesh
    }

    /// Matériau.
    pub fn material(&self) -> &Material {
        &self.material
    }

    /// Masse concentrée de chaque sommet (kg).
    pub fn masses(&self) -> &[f64] {
        &self.masses
    }

    /// Masse totale (kg).
    pub fn mass(&self) -> f64 {
        self.masses.iter().sum()
    }

    /// Volume au repos (m³).
    pub fn volume(&self) -> f64 {
        self.elements.iter().map(|e| e.volume).sum()
    }

    pub(crate) fn check(&self, x: &[DVec3]) -> Result<(), DeformableError> {
        if x.len() != self.mesh.rest.len() || !x.iter().all(|p| p.is_finite()) {
            return Err(DeformableError::InvalidInput(
                "positions : une par sommet, valeurs finies",
            ));
        }
        Ok(())
    }

    /// Énergie élastique (J) pour les positions `x`.
    pub fn energy(&self, x: &[DVec3]) -> Result<f64, DeformableError> {
        self.check(x)?;
        match &self.quadratic {
            Some(q) => q.energy(&self.elements, &self.compute, &self.material, x),
            None => element::energy(&self.elements, &self.compute, &self.material, x),
        }
    }

    /// Forces élastiques (N) sur chaque sommet pour les positions `x`.
    pub fn forces(&self, x: &[DVec3]) -> Result<Vec<DVec3>, DeformableError> {
        self.check(x)?;
        let mut out = vec![DVec3::ZERO; x.len()];
        self.elastic_forces(x, &mut out)?;
        Ok(out)
    }

    /// Équilibre statique sous des charges mortes `loads` (N par sommet), avec
    /// des sommets bloqués : `fixed` donne `(sommet, [x, y, z])`, `true` pour une
    /// composante bloquée à sa position de repos. Newton à rotations gelées dans
    /// la rigidité, factorisation directe ou gradient conjugué. Retourne les positions.
    ///
    /// Les blocages doivent supprimer les mouvements rigides, sinon le système
    /// est singulier et le calcul échoue.
    pub fn solve_static(
        &self,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
    ) -> Result<Vec<DVec3>, DeformableError> {
        let n = self.mesh.rest.len();
        if loads.len() != n || !loads.iter().all(|f| f.is_finite()) {
            return Err(DeformableError::InvalidInput(
                "charges : une par sommet, valeurs finies",
            ));
        }
        let mut free = vec![[true; 3]; n];
        for &(node, mask) in fixed {
            if node >= n {
                return Err(DeformableError::InvalidInput("sommet bloqué inconnu"));
            }
            for axis in 0..3 {
                free[node][axis] &= !mask[axis];
            }
        }
        let project = |v: &mut [DVec3]| {
            for (value, mask) in v.iter_mut().zip(&free) {
                for axis in 0..3 {
                    if !mask[axis] {
                        value[axis] = 0.0;
                    }
                }
            }
        };
        let norm = |v: &[DVec3]| v.iter().map(|a| a.length_squared()).sum::<f64>().sqrt();
        let scale = norm(loads).max(f64::MIN_POSITIVE);

        let extent = self
            .mesh
            .rest
            .iter()
            .map(|p| p.abs().max_element())
            .fold(f64::MIN_POSITIVE, f64::max);
        let mut x = self.mesh.rest.clone();
        let mut residual = vec![DVec3::ZERO; n];
        for _ in 0..NEWTON_LIMIT {
            let rotations = self.elastic_forces(&x, &mut residual)?;
            for (r, load) in residual.iter_mut().zip(loads) {
                *r += *load;
            }
            project(&mut residual);
            if norm(&residual) <= NEWTON_TOLERANCE * scale {
                return self.upright(x);
            }
            let step =
                self.conjugate_gradient(&rotations, &residual, &project, 0.0, 1.0, &[], &mut None)?;
            for (p, d) in x.iter_mut().zip(&step) {
                *p += *d;
            }
            // Le résidu plafonne au bruit d'arrondi de l'énergie (de l'ordre de
            // `1e-16 E L²`) : un pas négligeable devant la taille du solide arrête.
            if norm(&step) <= STEP_TOLERANCE * extent {
                return self.upright(x);
            }
        }
        Err(DeformableError::NotConverged("équilibre statique"))
    }

    /// Éléments retournés ou plats aux positions `x`, dans l'ordre. Un écrasement violent
    /// peut en produire pendant quelques pas : le modèle les redresse, mais la matière
    /// réelle serait alors hors du domaine de cette loi.
    pub fn inverted(&self, x: &[DVec3]) -> Result<Vec<usize>, DeformableError> {
        self.check(x)?;
        Ok((self.elements.iter().enumerate())
            .filter(|(_, e)| element::gradient(e, x).determinant() <= 0.0)
            .map(|(i, _)| i)
            .collect())
    }

    /// `x`, sauf si un élément y est retourné : un équilibre de ce genre n'est pas physique.
    fn upright(&self, x: Vec<DVec3>) -> Result<Vec<DVec3>, DeformableError> {
        match self.inverted(&x)?.first() {
            Some(&i) => Err(DeformableError::InvertedElement(i)),
            None => Ok(x),
        }
    }

    /// État au repos, immobile.
    pub fn rest_state(&self) -> State {
        State {
            positions: self.mesh.rest.clone(),
            velocities: vec![DVec3::ZERO; self.mesh.rest.len()],
        }
    }

    /// Énergie cinétique (J), masses concentrées.
    pub fn kinetic_energy(&self, state: &State) -> f64 {
        self.masses
            .iter()
            .zip(&state.velocities)
            .map(|(m, v)| 0.5 * m * v.length_squared())
            .sum()
    }

    /// Quantité de mouvement totale (kg·m/s).
    pub fn momentum(&self, state: &State) -> DVec3 {
        self.masses
            .iter()
            .zip(&state.velocities)
            .map(|(m, v)| *m * *v)
            .sum()
    }

    /// Moment cinétique total (kg·m²/s) autour de l'origine.
    pub fn angular_momentum(&self, state: &State) -> DVec3 {
        self.masses
            .iter()
            .zip(state.positions.iter().zip(&state.velocities))
            .map(|(m, (x, v))| *m * x.cross(*v))
            .sum()
    }

    /// Avance l'état d'un pas `time_step` (s, `> 0`) sous des charges `loads`
    /// (N par sommet, constantes pendant le pas), avec des sommets bloqués à leur
    /// position de repos et vitesse nulle (`fixed`, comme pour [`Self::solve_static`]).
    ///
    /// Newton sur `g(x') = (c/h²) M (x' − x − h v) − f(x') − f₀ = 0`, avec
    /// `c = 1`, `f₀ = 0` pour Euler implicite et `c = 4`, `f₀ = f(x)` pour la règle
    /// des trapèzes ; la rigidité est linéarisée à rotations gelées. Une erreur
    /// laisse l'état inchangé.
    pub fn step(
        &self,
        state: &mut State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
    ) -> Result<(), DeformableError> {
        self.step_constrained(state, loads, fixed, time_step, scheme, &[], None, None)
            .map(|_| ())
    }

    /// Comme [`Self::step`], avec des sommets **tenus sur une surface** : pour chaque
    /// `Some((n, s))` de `normals`, le déplacement du sommet selon `n` vaut `s`
    /// pendant le pas (`0` pour une surface fixe, `u·n h` pour une surface qui
    /// avance à la vitesse `u`). Retourne la force nette (N) sur chaque sommet **hors** de cette
    /// contrainte : `n · F > 0` signifie que le sommet tire sur la surface.
    ///
    /// `faces` : écarts linéarisés des points d'échantillonnage aux surfaces (fin de
    /// pas) que les faces de bord ne doivent pas traverser ; une pénalité `½ k (pénétration)²` sur des points d'échantillonnage
    /// des faces, ajoutée au résidu et à la rigidité de Newton.
    ///
    /// `warm` : positions de fin de pas d'un calcul voisin, point de départ de
    /// Newton à la place du prédicteur (le résultat ne change qu'à la tolérance
    /// près, le nombre d'itérations baisse).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn step_constrained(
        &self,
        state: &mut State,
        loads: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        normals: &[Option<(DVec3, f64)>],
        warm: Option<&[DVec3]>,
        faces: Option<&[Option<Gap>]>,
    ) -> Result<Vec<DVec3>, DeformableError> {
        let n = self.mesh.rest.len();
        if !normals.is_empty() && normals.len() != n {
            return Err(DeformableError::InvalidInput("normales : une par sommet"));
        }
        self.check(&state.positions)?;
        if !(time_step.is_finite() && time_step > 0.0) {
            return Err(DeformableError::InvalidInput(
                "le pas de temps doit être fini et strictement positif",
            ));
        }
        if state.velocities.len() != n
            || loads.len() != n
            || !state.velocities.iter().all(|v| v.is_finite())
            || !loads.iter().all(|f| f.is_finite())
        {
            return Err(DeformableError::InvalidInput(
                "vitesses et charges : une par sommet, valeurs finies",
            ));
        }
        let mut free = vec![[true; 3]; n];
        for &(node, mask) in fixed {
            if node >= n {
                return Err(DeformableError::InvalidInput("sommet bloqué inconnu"));
            }
            for axis in 0..3 {
                free[node][axis] &= !mask[axis];
            }
        }
        let project = |v: &mut [DVec3]| {
            for (value, mask) in v.iter_mut().zip(&free) {
                for axis in 0..3 {
                    if !mask[axis] {
                        value[axis] = 0.0;
                    }
                }
            }
            // Sommet tenu : on retire la composante normale, mais de la normale
            // restreinte aux axes libres. Retirer la normale entière après avoir annulé
            // les axes bloqués remettrait du mouvement sur ces axes : la projection ne
            // serait plus orthogonale, donc plus symétrique (gradient conjugué faux).
            for ((value, normal), mask) in v.iter_mut().zip(normals).zip(&free) {
                if let Some((nrm, _)) = normal {
                    let along = DVec3::new(
                        if mask[0] { nrm.x } else { 0.0 },
                        if mask[1] { nrm.y } else { 0.0 },
                        if mask[2] { nrm.z } else { 0.0 },
                    );
                    let length = along.length();
                    if length > 1e-12 {
                        let unit = along / length;
                        *value -= unit * value.dot(unit);
                    }
                }
            }
        };
        let h = time_step;
        let (coefficient, trapezoid) = match scheme {
            Scheme::BackwardEuler => (1.0, false),
            Scheme::Trapezoidal => (4.0, true),
        };
        let shift = coefficient / (h * h);
        // `d v_fin / d x_fin` : `1/h` (Euler implicite) ou `2/h` (trapèzes).
        let (alpha, beta) = self.damping;
        let rate = if trapezoid { 2.0 / h } else { 1.0 / h };
        let mass_shift = shift + alpha * rate;
        let stiff_shift = 1.0 + beta * rate;
        let extent = self
            .mesh
            .rest
            .iter()
            .map(|p| p.abs().max_element())
            .fold(f64::MIN_POSITIVE, f64::max);

        // Force au début du pas, pour les trapèzes.
        let mut start_force = vec![DVec3::ZERO; n];
        if trapezoid {
            let rotations = self.elastic_forces(&state.positions, &mut start_force)?;
            for (f, load) in start_force.iter_mut().zip(loads) {
                *f += *load;
            }
            // Amortissement au début du pas : `−C v₀`.
            if alpha != 0.0 || beta != 0.0 {
                let mut stiff_v = vec![DVec3::ZERO; n];
                self.elastic_apply(&rotations, &state.velocities, &mut stiff_v);
                for i in 0..n {
                    start_force[i] -=
                        state.velocities[i] * (alpha * self.masses[i]) + stiff_v[i] * beta;
                }
            }
        }
        // Prédicteur : mouvement libre à vitesse constante.
        let mut drift: Vec<DVec3> = state.velocities.iter().map(|v| *v * h).collect();
        project(&mut drift);
        for (d, held) in drift.iter_mut().zip(normals) {
            if let Some((nrm, shift)) = held {
                *d += *nrm * *shift;
            }
        }
        let mut x: Vec<DVec3> = state
            .positions
            .iter()
            .zip(&drift)
            .map(|(p, d)| *p + *d)
            .collect();
        if let Some(guess) = warm.filter(|g| g.len() == n && g.iter().all(|p| p.is_finite())) {
            x.copy_from_slice(guess);
            // Le départ respecte les contraintes de ce pas : sommets bloqués
            // immobiles, sommets tenus au déplacement normal imposé.
            for (xi, (p, mask)) in x.iter_mut().zip(state.positions.iter().zip(&free)) {
                for axis in 0..3 {
                    if !mask[axis] {
                        xi[axis] = p[axis];
                    }
                }
            }
            for ((xi, p), held) in x.iter_mut().zip(&state.positions).zip(normals) {
                if let Some((nrm, shift)) = held {
                    *xi += *nrm * (*shift - nrm.dot(*xi - *p));
                }
            }
        }
        let mut stiffness_diagonal: Option<Vec<DVec3>> = None;
        let mut residual = vec![DVec3::ZERO; n];
        let mut last_force = vec![DVec3::ZERO; n];
        let mut converged = false;
        let mut last_size = f64::INFINITY;
        for _ in 0..STEP_NEWTON_LIMIT {
            let rotations = self.elastic_forces(&x, &mut residual)?;
            // `residual` = f(x') ; on forme `−g = f(x') + f₀ + loads − shift M (x' − x − h v)`.
            for i in 0..n {
                let inertia =
                    shift * self.masses[i] * (x[i] - state.positions[i] - state.velocities[i] * h);
                let constant = if trapezoid { start_force[i] } else { loads[i] };
                let extra = if trapezoid { loads[i] } else { DVec3::ZERO };
                residual[i] += constant + extra - inertia;
            }
            // Amortissement à la fin du pas : `−C v'`, `K` aux rotations de `x'`.
            if alpha != 0.0 || beta != 0.0 {
                let end_velocity: Vec<DVec3> = x
                    .iter()
                    .zip(&state.positions)
                    .zip(&state.velocities)
                    .map(|((xi, x0), v0)| {
                        if trapezoid {
                            (*xi - *x0) * (2.0 / h) - *v0
                        } else {
                            (*xi - *x0) / h
                        }
                    })
                    .collect();
                let mut stiff_v = vec![DVec3::ZERO; n];
                self.elastic_apply(&rotations, &end_velocity, &mut stiff_v);
                for i in 0..n {
                    residual[i] -= end_velocity[i] * (alpha * self.masses[i]) + stiff_v[i] * beta;
                }
            }
            let mut touching = match faces {
                Some(surfaces) if self.face_stiffness > 0.0 => self.penalty_contacts(&x, surfaces),
                _ => Vec::new(),
            };
            if trapezoid {
                // L'équation des trapèzes est multipliée par deux (`f(x') + f₀`,
                // `2 charges`). La pénalité, prise à la fin du pas, y compte aussi deux
                // fois : le point pousse alors de `κ S ψ(d)`, comme en Euler implicite.
                for c in &mut touching {
                    c.force *= 2.0;
                    c.stiffness *= 2.0;
                }
            }
            for c in &touching {
                let force = c.normal * c.force;
                let sample = &c.sample;
                for (node, w) in sample.nodes.iter().zip(&sample.weights) {
                    residual[*node] += force * *w;
                }
            }
            last_force = residual.clone();
            project(&mut residual);
            let mut step = self.conjugate_gradient(
                &rotations,
                &residual,
                &project,
                mass_shift,
                stiff_shift,
                &touching,
                &mut stiffness_diagonal,
            )?;
            project(&mut step);
            let size = step.iter().map(|d| d.length_squared()).sum::<f64>().sqrt();
            for (p, d) in x.iter_mut().zip(&step) {
                *p += *d;
            }
            // Plancher d'arrondi : un système raide ne laisse pas descendre le pas sous
            // `~1e-13 × étendue`. Deux pas qui ne diminuent plus (rapport `≥ 1/2`) tous
            // deux sous `NOISE_STEP × étendue` tournent autour de la solution.
            if size <= self.tolerance.0 * extent
                || (size <= NOISE_STEP * extent
                    && last_size <= NOISE_STEP * extent
                    && size >= 0.5 * last_size)
            {
                converged = true;
                break;
            }
            last_size = size;
        }
        if !converged {
            return Err(DeformableError::NotConverged("pas de temps"));
        }
        for i in 0..n {
            let moved = x[i] - state.positions[i];
            state.velocities[i] = if trapezoid {
                moved * (2.0 / h) - state.velocities[i]
            } else {
                moved / h
            };
        }
        state.positions = x;
        project(&mut state.velocities);
        for (v, held) in state.velocities.iter_mut().zip(normals) {
            if let Some((nrm, shift)) = held {
                *v += *nrm * (*shift / h);
            }
        }
        Ok(last_force)
    }

    /// Sensibilité des réactions des sommets tenus, pour le couplage avec les
    /// corps rigides. À l'équilibre linéarisé du pas en `positions`
    /// (`A Δx = b` sur les directions libres, `A` la rigidité tangente du pas sans
    /// la pénalité des faces), chaque champ `push` de déplacements imposés en plus
    /// le long des normales tenues change la réaction nette `R = b − A Δx` de
    /// `dR = −A (w − P (P A P)⁻¹ P A w)`. Rend un `dR` par champ, ou `None` si le
    /// maillage n'a pas de factorisation directe (chaque champ coûterait une
    /// résolution itérative entière).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn reaction_sensitivity(
        &self,
        positions: &[DVec3],
        fixed: &[(usize, [bool; 3])],
        time_step: f64,
        scheme: Scheme,
        normals: &[Option<(DVec3, f64)>],
        pushes: &[Vec<DVec3>],
    ) -> Result<Option<Vec<Vec<DVec3>>>, DeformableError> {
        let Some(envelope) = &self.direct else {
            return Ok(None);
        };
        let n = self.mesh.rest.len();
        let projections = self.step_projections(fixed, normals);
        let h = time_step;
        let (coefficient, rate) = match scheme {
            Scheme::BackwardEuler => (1.0, 1.0 / h),
            Scheme::Trapezoidal => (4.0, 2.0 / h),
        };
        let (alpha, beta) = self.damping;
        let mass_shift = coefficient / (h * h) + alpha * rate;
        let stiff_shift = 1.0 + beta * rate;
        let mut scratch = vec![DVec3::ZERO; n];
        let rotations = self.elastic_forces(positions, &mut scratch)?;
        let blocks = self.elastic_blocks(&rotations);
        let values = envelope.factorize(
            &self.pattern,
            &blocks,
            &self.masses,
            (mass_shift, stiff_shift),
            &[],
            &projections,
        )?;
        let apply = |w: &[DVec3]| -> Vec<DVec3> {
            let mut out = vec![DVec3::ZERO; n];
            self.pattern.apply(&self.compute, &blocks, w, &mut out);
            for ((o, x), m) in out.iter_mut().zip(w).zip(&self.masses) {
                *o = *o * stiff_shift + *x * (mass_shift * m);
            }
            out
        };
        let changes = pushes
            .iter()
            .map(|w| {
                let rhs: Vec<DVec3> = apply(w)
                    .iter()
                    .zip(&projections)
                    .map(|(v, p)| *p * *v)
                    .collect();
                let y = envelope.apply_inverse(&values, &projections, &rhs);
                let moved: Vec<DVec3> = w.iter().zip(&y).map(|(a, b)| *a - *b).collect();
                apply(&moved).into_iter().map(|v| -v).collect()
            })
            .collect();
        Ok(Some(changes))
    }

    /// Résout `(mass_shift M + stiff_shift K) δ = rhs` sur les degrés de liberté
    /// libres (`mass_shift = 0`, `stiff_shift = 1` : équilibre statique), par
    /// gradient conjugué préconditionné. Si le maillage permet une factorisation
    /// directe (voir `direct.rs`), le gradient conjugué n'a droit qu'au nombre
    /// d'itérations qui coûte autant qu'elle : un système bien conditionné (solide
    /// mou) converge avant et garde exactement son résultat, un système mal
    /// conditionné (barre d'acier fine) passe à la factorisation.
    #[allow(clippy::too_many_arguments)]
    fn conjugate_gradient(
        &self,
        rotations: &[glam::DMat3],
        rhs: &[DVec3],
        project: &impl Fn(&mut [DVec3]),
        mass_shift: f64,
        stiff_shift: f64,
        touching: &[PenaltyContact],
        stiffness_diagonal: &mut Option<Vec<DVec3>>,
    ) -> Result<Vec<DVec3>, DeformableError> {
        let n = rhs.len();
        // `K` assemblée une fois par résolution : chaque produit ne lit plus que
        // ses blocs, au lieu de refaire la réponse de chaque élément.
        let blocks = self.elastic_blocks(rotations);
        let system = (mass_shift, stiff_shift, touching);
        let Some(envelope) = &self.direct else {
            let limit = 10 * 3 * n + 100;
            return self.iterate(
                &blocks,
                rhs,
                project,
                system,
                rotations,
                stiffness_diagonal,
                limit,
            );
        };
        // Coût d'une itération : un produit par les blocs (`18` opérations par
        // bloc) et une dizaine d'opérations vectorielles par degré de liberté.
        let iteration = 18.0 * blocks.len() as f64 + 30.0 * n as f64;
        let budget = (envelope.budget() / iteration).ceil() as usize;
        if budget > 0 {
            match self.iterate(
                &blocks,
                rhs,
                project,
                system,
                rotations,
                stiffness_diagonal,
                budget,
            ) {
                Err(DeformableError::NotConverged(_)) => {}
                done => return done,
            }
        }
        // Projection de chaque sommet : `project` agit sommet par sommet, ses
        // images des trois axes en sont les colonnes.
        let mut columns = [vec![DVec3::X; n], vec![DVec3::Y; n], vec![DVec3::Z; n]];
        for column in &mut columns {
            project(column);
        }
        let projections: Vec<glam::DMat3> = (0..n)
            .map(|i| glam::DMat3::from_cols(columns[0][i], columns[1][i], columns[2][i]))
            .collect();
        envelope.solve(
            &self.pattern,
            &blocks,
            &self.masses,
            mass_shift,
            stiff_shift,
            touching,
            &projections,
            rhs,
        )
    }

    /// Gradient conjugué préconditionné (Jacobi), au plus `limit` itérations.
    #[allow(clippy::too_many_arguments)]
    fn iterate(
        &self,
        blocks: &[glam::DMat3],
        rhs: &[DVec3],
        project: &impl Fn(&mut [DVec3]),
        (mass_shift, stiff_shift, touching): (f64, f64, &[PenaltyContact]),
        rotations: &[glam::DMat3],
        stiffness_diagonal: &mut Option<Vec<DVec3>>,
        limit: usize,
    ) -> Result<Vec<DVec3>, DeformableError> {
        let n = rhs.len();
        let dot = |a: &[DVec3], b: &[DVec3]| self.compute.sum(a.len(), |i| a[i].dot(b[i]));
        // Préconditionneur de Jacobi : inverse de la diagonale de
        // `mass_shift M + stiff_shift K + pénalité`.
        let mut inverse = vec![DVec3::ZERO; n];
        if PRECONDITION {
            // Diagonale de `K` : calculée une fois par pas (les rotations changent
            // peu d'une itération de Newton à l'autre), ce qui suffit à un
            // préconditionneur.
            let diagonal = stiffness_diagonal.get_or_insert_with(|| {
                let mut out = vec![DVec3::ZERO; n];
                self.elastic_diagonal(rotations, &mut out);
                out
            });
            inverse.copy_from_slice(diagonal);
            for (d, m) in inverse.iter_mut().zip(&self.masses) {
                *d = *d * stiff_shift + DVec3::splat(mass_shift * m);
            }
            for c in touching {
                let sample = &c.sample;
                for (node, w) in sample.nodes.iter().zip(&sample.weights) {
                    inverse[*node] += c.normal * c.normal * (c.stiffness * w * w);
                }
            }
        }
        for d in inverse.iter_mut() {
            for axis in 0..3 {
                d[axis] = if PRECONDITION && d[axis].is_finite() && d[axis] > 0.0 {
                    1.0 / d[axis]
                } else {
                    1.0
                };
            }
        }
        let precondition = |r: &[DVec3], z: &mut Vec<DVec3>| {
            z.clear();
            z.extend(r.iter().zip(&inverse).map(|(r, d)| *r * *d));
            project(z);
        };
        let mut solution = vec![DVec3::ZERO; n];
        let mut r = rhs.to_vec();
        let mut z = Vec::with_capacity(n);
        precondition(&r, &mut z);
        let mut p = z.clone();
        let mut k_p = vec![DVec3::ZERO; n];
        let mut rr = dot(&r, &r);
        let mut rz = dot(&r, &z);
        let stop = self.tolerance.1 * rr;
        for _ in 0..limit {
            if rr <= stop {
                return Ok(solution);
            }
            self.pattern.apply(&self.compute, blocks, &p, &mut k_p);
            if stiff_shift != 1.0 {
                for k in k_p.iter_mut() {
                    *k *= stiff_shift;
                }
            }
            if mass_shift != 0.0 {
                for ((k, q), m) in k_p.iter_mut().zip(&p).zip(&self.masses) {
                    *k += *q * (mass_shift * m);
                }
            }
            // Pénalité des faces : `k wᵢ wⱼ n nᵀ` par point en contact.
            for c in touching {
                let sample = &c.sample;
                let along: f64 = sample
                    .nodes
                    .iter()
                    .zip(&sample.weights)
                    .map(|(node, w)| w * c.normal.dot(p[*node]))
                    .sum();
                for (node, w) in sample.nodes.iter().zip(&sample.weights) {
                    k_p[*node] += c.normal * (c.stiffness * along * w);
                }
            }
            project(&mut k_p);
            let curvature = dot(&p, &k_p);
            if curvature.is_nan() || curvature <= 0.0 {
                return Err(DeformableError::NotConverged(
                    "gradient conjugué (rigidité singulière : blocages insuffisants ?)",
                ));
            }
            let alpha = rz / curvature;
            for i in 0..n {
                solution[i] += alpha * p[i];
                r[i] -= alpha * k_p[i];
            }
            // Une normale oblique laisse une erreur d'arrondi dans la direction
            // contrainte : elle ne s'éliminerait jamais d'elle-même.
            project(&mut r);
            rr = dot(&r, &r);
            precondition(&r, &mut z);
            let next = dot(&r, &z);
            let beta = next / rz;
            rz = next;
            for i in 0..n {
                p[i] = z[i] + beta * p[i];
            }
        }
        Err(DeformableError::NotConverged("gradient conjugué"))
    }
}

/// Réponse linéaire du pas à des forces : voir [`Solid::compliance`].
pub(crate) struct Compliance<'a> {
    envelope: &'a crate::direct::Envelope,
    values: Vec<f64>,
    projections: Vec<glam::DMat3>,
    /// Vitesse par déplacement : `1/h` en Euler implicite, `2/h` en trapèzes.
    pub(crate) rate: f64,
    /// Impulsion par force sur un pas : `h` en Euler implicite, `h/2` en trapèzes.
    pub(crate) reaction_time: f64,
}

impl Compliance<'_> {
    /// Déplacement `P (P A P)⁻¹ P f` sous la force `f` (N, un vecteur par sommet).
    pub(crate) fn respond(&self, force: &[DVec3]) -> Vec<DVec3> {
        let rhs: Vec<DVec3> = force
            .iter()
            .zip(&self.projections)
            .map(|(f, p)| *p * *f)
            .collect();
        self.envelope
            .apply_inverse(&self.values, &self.projections, &rhs)
    }
}
