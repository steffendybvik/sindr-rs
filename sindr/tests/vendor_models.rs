//! A part variant that is a vendor's SPICE model by reference (SIN-305):
//! the model file is found when placed, never kept in the library.

#![cfg(all(feature = "library", feature = "spice"))]

use sindr::design::Instance;
use sindr::element::{Resistor, VoltageSource};
use sindr::library::{Library, LibraryError};
use sindr::{solve_op, Circuit, CircuitElement, DesignError, ModelSource, SimError};

/// A unity-gain-capable amplifier. Its last port is a thermal node no part
/// pin has, and its internal net `nc` is named like a part pin it doesn't
/// use.
const MODEL: &str = "
* vendor buffer
.subckt buf out inn inp vp vn th
Rin inp inn 10meg
E1 nc 0 inp inn 1e5
Rout nc out 10
Rq vp vn 100k
Rth th 0 1k
.ends";

fn part(pins: &str) -> String {
    format!(
        r#"
format = "1.0"
[part]
name = "BUF1"
pins = ["OUT", "IN-", "IN+", "V+", "V-", "nc"]
default_variant = "vendor"

[variants.ideal]
[[variants.ideal.body]]
type = "resistor"
id = "R"
nodes = ["IN+", "OUT"]
resistance = 1.0

[variants.vendor]
subckt = {{ file = "buf.lib", name = "BUF", pins = {pins} }}
"#
    )
}

const PINS: &str = r#"["OUT", "IN-", "IN+", "V+", "V-", "~"]"#;

fn library(pins: &str) -> Library {
    let mut lib =
        Library::new().with_model_resolver(|file| (file == "buf.lib").then(|| MODEL.to_string()));
    lib.load_str(&part(pins)).unwrap();
    lib
}

fn bench() -> Circuit {
    let r = |id: &str, a: &str, b: &str, ohms| -> CircuitElement {
        CircuitElement::Resistor(Resistor {
            id: id.into(),
            nodes: [a.into(), b.into()],
            resistance: ohms,
        })
    };
    Circuit::new(
        "gnd",
        vec![
            VoltageSource::dc("V1", ["in", "gnd"], 2.0).into(),
            VoltageSource::dc("V2", ["vcc", "gnd"], 5.0).into(),
            r("RL", "out", "gnd", 10e3),
            r("RV", "vcc", "gnd", 10e3),
            // nc sits at 1 V unless something inside the part drives it.
            r("RNC1", "in", "nc", 1e6),
            r("RNC2", "nc", "gnd", 1e6),
        ],
    )
}

fn follower() -> Instance {
    Instance::named(
        "U1",
        "BUF1",
        [
            ("OUT", "out"),
            ("IN-", "out"),
            ("IN+", "in"),
            ("V+", "vcc"),
            ("V-", "gnd"),
            ("nc", "nc"),
        ],
    )
}

#[test]
fn a_vendor_model_is_read_when_placed_and_solves() {
    let lib = library(PINS);
    let block = lib.get("BUF1").unwrap();
    // The library keeps only the reference.
    assert!(block.variants["vendor"].components.is_empty());
    assert_eq!(
        lib.provenance("BUF1", "vendor").unwrap().source,
        ModelSource::Vendor
    );

    let mut c = bench();
    c.place(&lib, follower()).unwrap();
    let op = solve_op(&c).unwrap();
    assert!((op.voltage("out").unwrap() - 2.0).abs() < 1e-3);
    // The model's own `nc` stays inside it, not on the part's nc pin.
    assert!((op.voltage("nc").unwrap() - 1.0).abs() < 1e-9);

    // Its elements are named under the instance, the thermal port leaks
    // to ground on a net of its own.
    let flat = c.flatten().unwrap();
    let ids: Vec<&str> = flat.components.iter().map(|e| e.id()).collect();
    assert!(
        ids.iter()
            .any(|id| id.starts_with("U1.") && id.ends_with("leak")),
        "{ids:?}"
    );
    assert!(
        ids.iter().any(|id| id.eq_ignore_ascii_case("U1.E1")),
        "{ids:?}"
    );

    // The placed circuit carries the model, so it solves with no library.
    let back: Circuit = serde_json::from_str(&serde_json::to_string(&c).unwrap()).unwrap();
    assert_eq!(back, c);
    assert_eq!(solve_op(&back).unwrap().voltage("out"), op.voltage("out"));
}

#[test]
fn the_pin_map_may_be_a_table_by_port_number() {
    let table = r#"{ "1" = "OUT", "2" = "IN-", "3" = "IN+", "4" = "V+", "5" = "V-", "6" = "~" }"#;
    assert_eq!(
        library(table).get("BUF1").unwrap(),
        library(PINS).get("BUF1").unwrap()
    );
}

#[test]
fn a_model_port_given_twice_is_refused() {
    // `01` is port 1 again, which would leave a port out and shift the rest.
    let table = r#"{ "1" = "OUT", "01" = "IN-", "3" = "IN+", "4" = "V+", "5" = "V-", "6" = "~" }"#;
    let err = Library::new()
        .load_str(&part(table))
        .unwrap_err()
        .to_string();
    assert!(err.contains("given twice"), "{err}");
}

#[test]
fn a_missing_model_is_an_error_only_when_picked() {
    let mut lib = Library::new();
    lib.load_str(&part(PINS)).unwrap();
    let mut c = bench();
    let err = c.place(&lib, follower()).unwrap_err();
    assert!(
        matches!(&err, LibraryError::Model { variant, reason, .. }
            if variant == "vendor" && reason.contains("`buf.lib` isn't found")),
        "{err}"
    );
    assert!(c.instances.is_empty() && c.blocks.is_empty());
    // The other variant still places and solves.
    c.place(&lib, follower().with_variant("ideal")).unwrap();
    assert!((solve_op(&c).unwrap().voltage("out").unwrap() - 2.0).abs() < 1e-3);
}

#[test]
fn an_unread_vendor_model_is_refused_by_flattening() {
    let mut lib = Library::new();
    lib.load_str(&part(PINS)).unwrap();
    let mut c = bench();
    c.blocks
        .insert("BUF1".into(), lib.get("BUF1").unwrap().clone());
    c.instances.push(follower());
    match solve_op(&c).unwrap_err() {
        SimError::Design(DesignError::ModelNotLoaded { file, variant, .. }) => {
            assert_eq!((file.as_str(), variant.as_str()), ("buf.lib", "vendor"));
        }
        other => panic!("{other}"),
    }
}

#[test]
fn bad_pin_maps_are_refused() {
    let mut lib = Library::new();
    let err = lib
        .load_str(&part(r#"["OUT", "IN-", "IN+", "V+", "VEE", "~"]"#))
        .unwrap_err();
    assert!(
        err.to_string().contains("names `VEE`, which isn't a pin"),
        "{err}"
    );
    let err = lib.load_str(&part(r#"{ "0" = "OUT" }"#)).unwrap_err();
    assert!(err.to_string().contains("model port `0`"), "{err}");

    // Five ports mapped for a six-port model: found when placed.
    let lib = library(r#"["OUT", "IN-", "IN+", "V+", "V-"]"#);
    let err = bench().place(&lib, follower()).unwrap_err();
    assert!(
        err.to_string()
            .contains("has 6 ports, and the pin map gives 5"),
        "{err}"
    );
}

#[test]
fn model_files_are_found_in_a_folder_and_not_above_it() {
    let dir = std::env::temp_dir().join(format!("sindr-vendor-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("models")).unwrap();
    std::fs::write(dir.join("models/buf.lib"), MODEL).unwrap();
    std::fs::write(dir.join("up.lib"), MODEL).unwrap();

    let mut lib = Library::new().with_models(dir.join("models"));
    lib.load_str(&part(PINS)).unwrap();
    let mut c = bench();
    c.place(&lib, follower()).unwrap();

    lib.load_str(&part(PINS).replace("buf.lib", "../up.lib"))
        .unwrap();
    let err = bench().place(&lib, follower()).unwrap_err();
    assert!(err.to_string().contains("isn't found"), "{err}");
    std::fs::remove_dir_all(dir).unwrap();
}
