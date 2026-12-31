//! Saisie au clavier des dimensions de la forme à poser.

use winit::keyboard::KeyCode;

use crate::build::{Brush, LONGEST, THINNEST, metres};

/// Caractères au plus par champ.
const WIDTH: usize = 6;

/// Chiffre ou point d'une touche, sans Maj sur un clavier français. Le point est
/// aussi sur « , », « ; » et « : ».
pub fn typed(key: KeyCode) -> Option<char> {
    Some(match key {
        KeyCode::Digit0 | KeyCode::Numpad0 => '0',
        KeyCode::Digit1 | KeyCode::Numpad1 => '1',
        KeyCode::Digit2 | KeyCode::Numpad2 => '2',
        KeyCode::Digit3 | KeyCode::Numpad3 => '3',
        KeyCode::Digit4 | KeyCode::Numpad4 => '4',
        KeyCode::Digit5 | KeyCode::Numpad5 => '5',
        KeyCode::Digit6 | KeyCode::Numpad6 => '6',
        KeyCode::Digit7 | KeyCode::Numpad7 => '7',
        KeyCode::Digit8 | KeyCode::Numpad8 => '8',
        KeyCode::Digit9 | KeyCode::Numpad9 => '9',
        KeyCode::KeyM | KeyCode::Comma | KeyCode::Period | KeyCode::NumpadDecimal => '.',
        _ => return None,
    })
}

/// Ce qu'une touche fait d'une saisie ou d'un dessin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Answer {
    Stay,
    Finish,
    Cancel,
}

/// Saisie en cours : un champ par dimension de la forme. Le pinceau suit chaque
/// frappe tant que le nombre est valable, donc l'aperçu aussi.
pub struct Sizes {
    /// Pinceau avant la saisie, pour l'annuler.
    before: Brush,
    /// Texte de chaque champ, dans l'ordre de `Form::dimensions`.
    texts: Vec<String>,
    field: usize,
    /// La prochaine frappe remplace le champ entier.
    fresh: bool,
}

impl Sizes {
    pub fn new(brush: &Brush) -> Self {
        let mut sizes = Self {
            before: *brush,
            texts: Vec::new(),
            field: 0,
            fresh: true,
        };
        sizes.refresh(brush);
        sizes
    }

    fn refresh(&mut self, brush: &Brush) {
        let dimensions = brush.form.dimensions().iter();
        self.texts = dimensions
            .map(|&(_, axis)| metres(brush.size[axis]))
            .collect();
        self.fresh = true;
    }

    /// Dimension écrite dans un champ, si elle est permise.
    fn value(text: &str) -> Option<f64> {
        let value = text.parse().ok()?;
        (THINNEST..=LONGEST).contains(&value).then_some(value)
    }

    /// Reporte le champ courant sur le pinceau s'il est valable.
    fn apply(&self, brush: &mut Brush) {
        if let Some(value) = Self::value(&self.texts[self.field]) {
            brush.size[brush.form.dimensions()[self.field].1] = value;
        }
    }

    /// Une touche de la saisie : valider et annuler reviennent à l'appelant.
    pub fn key(&mut self, key: KeyCode, brush: &mut Brush) -> Answer {
        match key {
            KeyCode::Tab => self.next(),
            KeyCode::Backspace => self.erase(brush),
            KeyCode::Enter | KeyCode::NumpadEnter => return Answer::Finish,
            KeyCode::Escape => return Answer::Cancel,
            _ => {
                if let Some(c) = typed(key) {
                    self.write(c, brush);
                }
            }
        }
        Answer::Stay
    }

    /// Chiffre ou point.
    pub fn write(&mut self, c: char, brush: &mut Brush) {
        let text = &mut self.texts[self.field];
        if std::mem::take(&mut self.fresh) {
            text.clear();
        }
        if text.len() < WIDTH && !(c == '.' && text.contains('.')) {
            text.push(c);
        }
        self.apply(brush);
    }

    pub fn erase(&mut self, brush: &mut Brush) {
        self.fresh = false;
        self.texts[self.field].pop();
        self.apply(brush);
    }

    pub fn next(&mut self) {
        self.field = (self.field + 1) % self.texts.len();
        self.fresh = true;
    }

    /// Molette : le champ courant change d'un cran.
    pub fn turn(&mut self, notches: i32, brush: &mut Brush) {
        brush.resize(brush.form.dimensions()[self.field].1, notches);
        self.refresh(brush);
    }

    /// Tous les champs sont valables ; sinon, le premier qui ne l'est pas est
    /// choisi.
    pub fn check(&mut self) -> bool {
        let wrong = self.texts.iter().position(|t| Self::value(t).is_none());
        if let Some(field) = wrong {
            self.field = field;
            self.fresh = true;
        }
        wrong.is_none()
    }

    /// Le pinceau d'avant la saisie.
    pub fn before(&self) -> Brush {
        self.before
    }

    pub fn lines(&self) -> Vec<String> {
        let mut lines =
            vec!["DIMENSIONS EN M   (TAB: SUIVANTE, ENTREE: VALIDER, ECHAP: ANNULER)".to_string()];
        let names = self.before.form.dimensions().iter().map(|(name, _)| name);
        for (index, (name, text)) in names.zip(&self.texts).enumerate() {
            let current = index == self.field;
            let mark = if current { ">" } else { " " };
            // Les crochets marquent le champ où l'on écrit.
            let shown = if current {
                format!("[{text}]")
            } else {
                format!(" {text}")
            };
            let limits = if Self::value(text).is_some() {
                String::new()
            } else {
                format!("   DE {} A {}", metres(THINNEST), metres(LONGEST))
            };
            lines.push(format!("{mark} {name} : {shown}{limits}"));
        }
        lines
    }
}

#[cfg(test)]
mod tests {
    use engine_core::DVec3;

    use super::*;
    use crate::build::Form;

    fn typed(sizes: &mut Sizes, text: &str, brush: &mut Brush) {
        for c in text.chars() {
            sizes.write(c, brush);
        }
    }

    #[test]
    fn typed_sizes_reach_the_brush() {
        let mut brush = Brush::default();
        let mut sizes = Sizes::new(&brush);
        typed(&mut sizes, "1.25", &mut brush);
        sizes.next();
        typed(&mut sizes, "3", &mut brush);
        sizes.next();
        typed(&mut sizes, "0.055", &mut brush);
        assert!(sizes.check());
        assert_eq!(brush.size, DVec3::new(1.25, 3.0, 0.055));
        // Le volume suit.
        let volume = brush.model().unwrap().volume;
        assert!((volume - 1.25 * 3.0 * 0.055).abs() <= 1e-12);
        assert_eq!(sizes.before().size, DVec3::splat(0.4));
        // Effacer reprend le texte, sans le remplacer.
        sizes.erase(&mut brush);
        assert_eq!(brush.size.z, 0.05);
        // La molette part de la valeur écrite.
        sizes.next();
        sizes.turn(1, &mut brush);
        assert!((brush.size.x - 1.4).abs() <= 1e-12, "{}", brush.size.x);
        assert_eq!(sizes.texts[0], "1.4");
    }

    #[test]
    fn wrong_sizes_are_kept_out_and_pointed_at() {
        let mut brush = Brush::default();
        let mut sizes = Sizes::new(&brush);
        for wrong in ["0", "101", ".", "0.001", "1.2.3"] {
            sizes.fresh = true;
            typed(&mut sizes, wrong, &mut brush);
            assert!(brush.model().is_ok(), "{wrong}");
            assert!((THINNEST..=LONGEST).contains(&brush.size.x), "{wrong}");
        }
        // Le second point est ignoré.
        assert_eq!(sizes.texts[0], "1.23");
        for _ in 0..5 {
            sizes.erase(&mut brush);
        }
        sizes.next();
        assert!(!sizes.check());
        assert_eq!(sizes.field, 0);
        assert!(sizes.lines()[1].ends_with("DE 0.005 A 100.0"));
    }

    #[test]
    fn each_form_shows_only_its_own_dimensions() {
        for (form, count) in [(Form::Block, 3), (Form::Sphere, 1), (Form::Cylinder, 2)] {
            let brush = Brush {
                form,
                ..Brush::default()
            };
            assert_eq!(Sizes::new(&brush).texts.len(), count);
        }
    }
}
