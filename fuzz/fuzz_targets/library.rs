//! Arbitrary part and module files into `sindr::library`, then placed with
//! parameter values drawn from the input, flattened, validated and sent
//! through JSON. Nothing may panic: a bad file is a `LibraryError`, a bad
//! placement a `DesignError`, and a placed circuit survives a JSON round
//! trip.
//!
//! The first byte picks how many trailing bytes pick parameter values; the
//! rest, up to that tail, is the file's text.

#![no_main]

use libfuzzer_sys::fuzz_target;
use sindr::design::Instance;
use sindr::library::Library;
use sindr::{validate_circuit, Circuit};

/// Values an instance might set, including ones that must be refused.
const VALUES: &[&str] = &[
    "0", "1", "220", "4.7k", "1e308", "-1e308", "nan", "inf", "1/0", "-1", "{r * 2}",
    "{v(a)}", "{time}", "{pi}", "{nosuch}", "", "{",
];

fuzz_target!(|data: &[u8]| {
    let Some((&first, rest)) = data.split_first() else {
        return;
    };
    let tail = usize::from(first % 8).min(rest.len());
    let (text, picks) = rest.split_at(rest.len() - tail);
    let Ok(text) = std::str::from_utf8(text) else {
        return;
    };
    let mut lib = Library::new();
    let Ok(name) = lib.load_str(text) else {
        return;
    };
    let block = lib.get(&name).expect("just loaded");
    let nets: Vec<String> = (0..block.ports.len()).map(|k| format!("n{k}")).collect();
    let mut instance = Instance::new("X1", name.clone(), nets);
    let params: Vec<String> = block.params.keys().cloned().collect();
    for (k, &pick) in picks.iter().enumerate() {
        if let Some(param) = params.get(k % params.len().max(1)) {
            let value = VALUES[usize::from(pick) % VALUES.len()];
            instance = instance.with_param_expr(param.clone(), value);
        }
    }
    let mut circuit = Circuit::new("n0", vec![]);
    if circuit.place(&lib, instance).is_err() {
        return;
    }
    let _ = circuit.flatten();
    let _ = validate_circuit(&circuit);
    let json = serde_json::to_string(&circuit).expect("a placed circuit serialises");
    let back: Circuit = serde_json::from_str(&json).expect("and reads back");
    assert_eq!(back, circuit);
});
