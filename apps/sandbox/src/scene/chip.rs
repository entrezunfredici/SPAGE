//! Puces qui exécutent un programme : on ne simule pas leurs transistors, seulement leurs
//! instructions et leurs broches.
//!
//! Le langage tient une instruction par ligne (voir
//! `.agents/knowledge/physics/electromagnetism/chips.md`). Chaque instruction prend un cycle.

use std::collections::BTreeMap;
use std::sync::OnceLock;

/// Broches d'entrée et de sortie.
pub const PINS: usize = 8;
/// Cases d'une puce mémoire.
pub const CELLS: usize = 4096;
/// Dossier des programmes du joueur, relatif au dossier de lancement.
pub const FOLDER: &str = "programmes";

/// Programmes fournis.
const PROVIDED: [(&str, &str); 4] = [
    (
        "CLIGNOTANT",
        "debut:
         sortie 0 1
         sortie 4 0
         attendre 0.5
         sortie 0 0
         sortie 4 1
         attendre 0.5
         aller debut",
    ),
    (
        "BOUTON",
        "debut:
         si entree 3 == 1 aller appuye
         sortie 0 0
         sortie 4 1
         aller debut
         appuye:
         sortie 0 1
         sortie 4 0
         aller debut",
    ),
    (
        "COMPTEUR",
        "n = 0
         debut:
         n = n + 1
         afficher n
         b = n % 2
         sortie 0 b
         attendre 1
         aller debut",
    ),
    (
        "VOLTMETRE",
        "debut:
         v = tension 3
         afficher v
         haut = v > 6
         sortie 0 haut
         attendre 0.1
         aller debut",
    ),
];

/// Une valeur lue : nombre, variable, broche.
#[derive(Debug, Clone, PartialEq)]
enum Value {
    Number(f64),
    /// Numéro de la variable.
    Variable(usize),
    /// Niveau logique d'une broche, 0 ou 1.
    Input(Box<Value>),
    /// Tension d'une broche, en volts.
    Volts(Box<Value>),
}

/// Une valeur, ou une opération entre deux.
#[derive(Debug, Clone, PartialEq)]
struct Expression {
    left: Value,
    right: Option<(&'static str, Value)>,
}

#[derive(Debug, Clone, PartialEq)]
enum Instruction {
    Set(usize, Expression),
    Output(Value, Value),
    Store(Value, Value),
    Load(usize, Value),
    Wait(Value),
    Show(Value),
    Jump(usize),
    JumpIf(Expression, usize),
}

/// Un programme traduit.
#[derive(Debug, Clone, PartialEq)]
pub struct Program {
    pub name: String,
    code: Vec<Instruction>,
}

const OPERATORS: [&str; 13] = [
    "+", "-", "*", "/", "%", "<", ">", "<=", ">=", "==", "!=", "et", "ou",
];

fn value(words: &[&str], names: &mut Vec<String>) -> Option<(Value, usize)> {
    let first = *words.first()?;
    Some(match first {
        "entree" | "tension" => {
            let (pin, used) = value(&words[1..], names)?;
            let pin = Box::new(pin);
            let read = if first == "entree" {
                Value::Input(pin)
            } else {
                Value::Volts(pin)
            };
            (read, used + 1)
        }
        _ => match first.parse::<f64>() {
            Ok(number) if number.is_finite() => (Value::Number(number), 1),
            _ => (Value::Variable(variable(first, names)?), 1),
        },
    })
}

fn name(word: &str) -> Option<String> {
    let good = word.starts_with(|c: char| c.is_alphabetic())
        && word.chars().all(|c| c.is_alphanumeric() || c == '_');
    good.then(|| word.into())
}

/// Le numéro d'une variable, nouveau à sa première rencontre.
fn variable(word: &str, names: &mut Vec<String>) -> Option<usize> {
    let word = name(word)?;
    let known = names.iter().position(|n| *n == word);
    Some(known.unwrap_or_else(|| {
        names.push(word);
        names.len() - 1
    }))
}

/// Toute la suite de mots, ou rien.
fn expression(words: &[&str], names: &mut Vec<String>) -> Option<Expression> {
    let (left, used) = value(words, names)?;
    let rest = &words[used..];
    let right = match rest.first() {
        None => None,
        Some(word) => {
            let operator = OPERATORS.into_iter().find(|o| o == word)?;
            let (right, used) = value(&rest[1..], names)?;
            if used + 1 != rest.len() {
                return None;
            }
            Some((operator, right))
        }
    };
    Some(Expression { left, right })
}

/// Toute la suite de mots en une seule valeur.
fn single(words: &[&str], names: &mut Vec<String>) -> Option<Value> {
    value(words, names)
        .filter(|(_, used)| *used == words.len())
        .map(|(v, _)| v)
}

/// `memoire[a]` → `a`.
fn cell(word: &str, names: &mut Vec<String>) -> Option<Value> {
    let inside = word.strip_prefix("memoire[")?.strip_suffix(']')?;
    single(&[inside], names)
}

impl Program {
    /// Traduit un texte ; l'erreur donne la ligne qui ne se comprend pas. `#` commente.
    pub fn parse(title: &str, text: &str) -> Result<Self, String> {
        let lines: Vec<(usize, Vec<&str>)> = (text.lines().enumerate())
            .map(|(k, line)| {
                let line = line.split('#').next().unwrap_or("");
                (k + 1, line.split_whitespace().collect::<Vec<_>>())
            })
            .filter(|(_, words)| !words.is_empty())
            .collect();
        let label = |words: &[&str]| match words {
            [word] => word.strip_suffix(':').and_then(name),
            _ => None,
        };
        let mut labels = BTreeMap::new();
        let mut rank = 0;
        for (_, words) in &lines {
            match label(words) {
                Some(found) => {
                    labels.insert(found, rank);
                }
                None => rank += 1,
            }
        }
        let mut code = Vec::new();
        let mut names = Vec::new();
        let names = &mut names;
        for (number, words) in &lines {
            if label(words).is_some() {
                continue;
            }
            let found = match words[..] {
                ["aller", to] => labels.get(to).map(|&to| Instruction::Jump(to)),
                ["si", .., "aller", to] => expression(&words[1..words.len() - 2], names)
                    .zip(labels.get(to))
                    .map(|(test, &to)| Instruction::JumpIf(test, to)),
                ["attendre", ..] => single(&words[1..], names).map(Instruction::Wait),
                ["afficher", ..] => single(&words[1..], names).map(Instruction::Show),
                ["sortie", ..] => value(&words[1..], names).and_then(|(pin, used)| {
                    let level = single(&words[1 + used..], names)?;
                    Some(Instruction::Output(pin, level))
                }),
                [target, "=", ..] if target.starts_with("memoire[") => {
                    match (cell(target, names), single(&words[2..], names)) {
                        (Some(at), Some(v)) => Some(Instruction::Store(at, v)),
                        _ => None,
                    }
                }
                [target, "=", source] if source.starts_with("memoire[") => {
                    match (variable(target, names), cell(source, names)) {
                        (Some(to), Some(at)) => Some(Instruction::Load(to, at)),
                        _ => None,
                    }
                }
                [target, "=", ..] => match variable(target, names) {
                    Some(to) => expression(&words[2..], names).map(|e| Instruction::Set(to, e)),
                    None => None,
                },
                _ => None,
            };
            let found = found.ok_or_else(|| format!("LIGNE {number}: {}", words.join(" ")))?;
            code.push(found);
        }
        Ok(Self {
            name: title.into(),
            code,
        })
    }
}

/// Les programmes fournis, puis ceux du dossier [`FOLDER`], et les fichiers refusés.
pub fn library() -> &'static (Vec<Program>, Vec<String>) {
    static LIBRARY: OnceLock<(Vec<Program>, Vec<String>)> = OnceLock::new();
    LIBRARY.get_or_init(|| {
        let mut programs: Vec<Program> = (PROVIDED.iter())
            .map(|(title, text)| Program::parse(title, text).expect("programme fourni"))
            .collect();
        let mut refused = Vec::new();
        let mut files: Vec<_> = std::fs::read_dir(FOLDER)
            .into_iter()
            .flatten()
            .flatten()
            .map(|entry| entry.path())
            .filter(|path| path.extension().is_some_and(|e| e == "txt"))
            .collect();
        files.sort();
        for path in files {
            let title = path
                .file_stem()
                .map_or_else(String::new, |s| s.to_string_lossy().to_uppercase());
            let Ok(text) = std::fs::read_to_string(&path) else {
                continue;
            };
            match Program::parse(&title, &text.to_lowercase()) {
                Ok(program) => programs.push(program),
                Err(error) => refused.push(format!("PROGRAMME {title} REFUSE, {error}")),
            }
        }
        (programs, refused)
    })
}

/// Ce qu'une broche fait : lue, ou tirée vers le `+` ou le `−`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Pin {
    #[default]
    Input,
    Low,
    High,
}

/// L'état d'un processeur.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Processor {
    next: usize,
    variables: Vec<f64>,
    pub pins: [Pin; PINS],
    /// Temps d'attente restant, en s.
    asleep: f64,
    /// Dernière valeur affichée.
    pub shown: Option<f64>,
}

impl Processor {
    /// Exécute `program` pendant `dt` secondes à `clock` instructions par seconde. `volts` :
    /// les broches devant le `−`, sous une alimentation de `supply` volts. `memory` : la
    /// mémoire reliée, vide s'il n'y en a pas. Le programme s'arrête à sa fin.
    pub fn run(
        &mut self,
        program: &Program,
        dt: f64,
        clock: f64,
        supply: f64,
        volts: [f64; PINS],
        memory: &mut [f64],
    ) {
        if self.asleep > 0.0 {
            self.asleep -= dt;
            if self.asleep > 1e-9 {
                return;
            }
        }
        for _ in 0..(dt * clock) as u64 {
            let Some(instruction) = program.code.get(self.next) else {
                return;
            };
            self.next += 1;
            let variables = &self.variables;
            let read = |v: &Value| read(v, variables, supply, &volts);
            match instruction {
                Instruction::Set(to, e) => {
                    let found = evaluate(e, variables, supply, &volts);
                    set(&mut self.variables, *to, found);
                }
                Instruction::Output(pin, level) => {
                    let level = if read(level) != 0.0 {
                        Pin::High
                    } else {
                        Pin::Low
                    };
                    if let Some(pin) = self.pins.get_mut(read(pin) as usize) {
                        *pin = level;
                    }
                }
                Instruction::Store(at, value) => {
                    let (at, value) = (read(at) as usize, read(value));
                    if let Some(cell) = memory.get_mut(at) {
                        *cell = value;
                    }
                }
                Instruction::Load(to, at) => {
                    let found = memory.get(read(at) as usize).copied().unwrap_or(0.0);
                    set(&mut self.variables, *to, found);
                }
                Instruction::Wait(seconds) => {
                    let seconds = read(seconds);
                    if seconds > 0.0 {
                        self.asleep = seconds;
                        return;
                    }
                }
                Instruction::Show(value) => self.shown = Some(read(value)),
                Instruction::Jump(to) => self.next = *to,
                Instruction::JumpIf(test, to) => {
                    if evaluate(test, variables, supply, &volts) != 0.0 {
                        self.next = *to;
                    }
                }
            }
        }
    }
}

fn set(variables: &mut Vec<f64>, rank: usize, value: f64) {
    if rank >= variables.len() {
        variables.resize(rank + 1, 0.0);
    }
    variables[rank] = value;
}

fn read(v: &Value, variables: &[f64], supply: f64, volts: &[f64; PINS]) -> f64 {
    let pin = |v: &Value| {
        volts
            .get(read(v, variables, supply, volts) as usize)
            .copied()
    };
    match v {
        Value::Number(n) => *n,
        Value::Variable(rank) => variables.get(*rank).copied().unwrap_or(0.0),
        // Un 1 logique au-delà de la moitié de l'alimentation.
        Value::Input(at) => f64::from(pin(at).is_some_and(|v| v > 0.5 * supply)),
        Value::Volts(at) => pin(at).unwrap_or(0.0),
    }
}

fn evaluate(e: &Expression, variables: &[f64], supply: f64, volts: &[f64; PINS]) -> f64 {
    let a = read(&e.left, variables, supply, volts);
    let Some((operator, right)) = &e.right else {
        return a;
    };
    let b = read(right, variables, supply, volts);
    // Une division par zéro donne zéro.
    let safe = |x: f64| if x.is_finite() { x } else { 0.0 };
    match *operator {
        "+" => safe(a + b),
        "-" => safe(a - b),
        "*" => safe(a * b),
        "/" => safe(a / b),
        "%" => safe(a % b),
        "<" => f64::from(a < b),
        ">" => f64::from(a > b),
        "<=" => f64::from(a <= b),
        ">=" => f64::from(a >= b),
        "==" => f64::from(a == b),
        "!=" => f64::from(a != b),
        "et" => f64::from(a != 0.0 && b != 0.0),
        _ => f64::from(a != 0.0 || b != 0.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(text: &str, seconds: f64, volts: [f64; PINS], memory: &mut [f64]) -> Processor {
        let program = Program::parse("ESSAI", text).unwrap();
        let mut processor = Processor::default();
        for _ in 0..(seconds * 120.0) as u32 {
            processor.run(&program, 1.0 / 120.0, 1e5, 12.0, volts, memory);
        }
        processor
    }

    #[test]
    fn a_program_counts_loops_and_uses_memory() {
        // Somme des nombres de 1 à 100, gardée puis relue.
        let text = "n = 0
                    s = 0
                    boucle:
                    n = n + 1
                    s = s + n   # commentaire
                    si n < 100 aller boucle
                    memoire[7] = s
                    r = memoire[7]
                    afficher r";
        let mut memory = [0.0; 16];
        assert_eq!(run(text, 0.1, [0.0; PINS], &mut memory).shown, Some(5050.0));
        assert_eq!(memory[7], 5050.0);
        // Sans mémoire reliée, ce qu'on y met est perdu.
        assert_eq!(run(text, 0.1, [0.0; PINS], &mut []).shown, Some(0.0));
    }

    #[test]
    fn pins_are_read_and_driven_and_waiting_takes_time() {
        let mut volts = [0.0; PINS];
        volts[3] = 7.0;
        let text = "x = entree 3
                    sortie 1 x
                    v = tension 3
                    afficher v
                    attendre 1
                    sortie 1 0";
        let early = run(text, 0.5, volts, &mut []);
        assert_eq!((early.pins[1], early.shown), (Pin::High, Some(7.0)));
        assert_eq!(run(text, 1.2, volts, &mut []).pins[1], Pin::Low);
        // Sous la moitié de l'alimentation, c'est un 0.
        volts[3] = 5.0;
        assert_eq!(run(text, 0.5, volts, &mut []).pins[1], Pin::Low);
    }

    #[test]
    fn a_wrong_line_is_named_and_the_provided_programs_read() {
        let error = Program::parse("X", "a = 1\nsauter 3").unwrap_err();
        assert!(error.contains("LIGNE 2"), "{error}");
        assert!(Program::parse("X", "aller nulle_part").is_err());
        assert!(library().0.len() >= PROVIDED.len());
    }
}
