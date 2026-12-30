//! A part variant that is a vendor's SPICE model by reference:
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
format = "0.1"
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

/// A part whose `vendor` variant's model declares `.global vdd`, and a
/// module with a net of its own named `vdd`.
const GLOBAL_PART: &str = r#"
format = "0.1"
[part]
name = "GP"
pins = ["A", "B"]
default_variant = "ideal"
[variants.ideal]
[[variants.ideal.body]]
type = "resistor"
id = "R"
nodes = ["A", "B"]
resistance = 1000.0
[variants.vendor]
subckt = { file = "g.lib", name = "X", pins = ["A", "B"] }
"#;

const OWN_VDD: &str = r#"
format = "0.1"
[module]
name = "OWN"
pins = ["A", "B"]
[[body]]
type = "resistor"
id = "R1"
nodes = ["A", "vdd"]
resistance = 1000.0
[[body]]
type = "resistor"
id = "R2"
nodes = ["vdd", "B"]
resistance = 1000.0
"#;

fn global_library() -> Library {
    let mut lib = Library::new().with_model_resolver(|f| {
        (f == "g.lib").then(|| {
            ".global vdd\n.subckt X a b\nR1 a vdd 1k\nR2 vdd b 1k\nZ9 a b b foo\n.ends\n"
                .to_string()
        })
    });
    lib.load_str(GLOBAL_PART).unwrap();
    lib.load_str(OWN_VDD).unwrap();
    lib
}

fn one_volt() -> Circuit {
    Circuit::new(
        "gnd",
        vec![VoltageSource::dc("V1", ["in", "gnd"], 1.0).into()],
    )
}

#[test]
fn a_global_from_an_earlier_model_refuses_a_later_block_with_that_net() {
    let lib = global_library();
    let mut c = one_volt();
    c.place(
        &lib,
        Instance::new("U1", "GP", ["in", "gnd"]).with_variant("vendor"),
    )
    .unwrap();
    let before = c.clone();
    let err = c
        .place(&lib, Instance::new("M1", "OWN", ["in", "gnd"]))
        .unwrap_err();
    assert!(
        matches!(&err, LibraryError::Model { reason, .. } if reason.contains("`.global vdd`") && reason.contains("`OWN`")),
        "{err}"
    );
    assert_eq!(
        c, before,
        "a refused placement leaves the circuit as it was"
    );
    // The same part's vendor model again means the same shared net.
    c.place(
        &lib,
        Instance::new("U2", "GP", ["in", "gnd"]).with_variant("vendor"),
    )
    .unwrap();
    // As does the ideal variant, though the circuit has its vendor model read.
    c.place(&lib, Instance::new("U3", "GP", ["in", "gnd"]))
        .unwrap();
}

#[test]
fn an_unpicked_vendor_model_is_not_read() {
    let lib = global_library();
    let mut c = one_volt();
    c.place(&lib, Instance::new("M1", "OWN", ["in", "gnd"]))
        .unwrap();
    // GP's `vendor` model has `.global vdd` and a line sindr skips, but
    // `ideal` is picked: no conflict and no warning.
    let warnings = c
        .place(&lib, Instance::new("U1", "GP", ["in", "gnd"]))
        .unwrap();
    assert!(warnings.is_empty(), "{warnings:?}");
    assert!(c.globals.is_empty());
    assert!(c.blocks["GP"].variants["vendor"].components.is_empty());
    // Picking it later reads it then, and refuses the clash.
    let err = c
        .place(
            &lib,
            Instance::new("U2", "GP", ["in", "gnd"]).with_variant("vendor"),
        )
        .unwrap_err();
    assert!(matches!(err, LibraryError::Model { .. }), "{err}");
}

#[test]
fn a_missing_model_inside_a_module_is_refused_when_placed() {
    let mut lib = Library::new();
    lib.load_str(
        r#"
format = "0.1"
[part]
name = "P"
pins = ["A", "B"]
default_variant = "vendor"
[variants.ideal]
[[variants.ideal.body]]
type = "resistor"
id = "R"
nodes = ["A", "B"]
resistance = 1000.0
[variants.vendor]
subckt = { file = "missing.lib", name = "X", pins = ["A", "B"] }
"#,
    )
    .unwrap();
    lib.load_str(
        r#"
format = "0.1"
[module]
name = "M"
pins = ["A", "B"]
[[instances]]
id = "U1"
block = "P"
nodes = ["A", "B"]
"#,
    )
    .unwrap();
    let mut c = one_volt();
    let err = c
        .place(&lib, Instance::new("M1", "M", ["in", "gnd"]))
        .unwrap_err();
    assert!(
        matches!(&err, LibraryError::Model { name, variant, .. } if name == "P" && variant == "vendor"),
        "{err}"
    );
    assert!(c.instances.is_empty() && c.blocks.is_empty());
}

#[test]
fn a_vendor_model_s_own_subckts_are_named_inside_the_part() {
    let mut lib = Library::new().with_model_resolver(|f| {
        (f == "n.lib").then(|| {
            ".subckt half a b\nR1 a b 1k\n.ends\n\
             .subckt X a b\nXH1 a m half\nXH2 m b half\n.ends\n"
                .to_string()
        })
    });
    lib.load_str(
        r#"
format = "0.1"
[part]
name = "NP"
pins = ["A", "B"]
[variants.vendor]
subckt = { file = "n.lib", name = "X", pins = ["A", "B"] }
"#,
    )
    .unwrap();
    let mut c = one_volt();
    c.place(
        &lib,
        Instance::new("U1", "NP", ["in", "gnd"]).with_variant("vendor"),
    )
    .unwrap();
    let inner: Vec<_> = c.blocks["NP"].variants["vendor"]
        .instances
        .iter()
        .map(|i| i.block.as_str())
        .collect();
    assert_eq!(inner, ["NP:vendor:half", "NP:vendor:half"]);
    assert!(c.blocks.contains_key("NP:vendor:half"));
    let op = solve_op(&c).unwrap();
    // 2 kΩ across 1 V.
    assert!((op.current("V1").unwrap() + 0.5e-3).abs() < 1e-9);
}

#[test]
fn a_model_read_later_keeps_its_own_net_off_the_circuit_s_global() {
    let mut lib = global_library();
    lib.load_str(
        r#"
format = "0.1"
[part]
name = "Q"
pins = ["A", "B"]
default_variant = "ideal"
[variants.ideal]
[[variants.ideal.body]]
type = "resistor"
id = "R"
nodes = ["A", "B"]
resistance = 1000.0
[variants.vendor]
subckt = { file = "q.lib", name = "Y", pins = ["A", "B"] }
"#,
    )
    .unwrap();
    let lib = lib.with_model_resolver(|f| match f {
        "g.lib" => Some(".global vdd\n.subckt X a b\nR1 a vdd 1k\nR2 vdd b 1k\n.ends\n".into()),
        // `vdd` is this model's own net, not the global one.
        "q.lib" => Some(".subckt Y a b\nR1 a vdd 1k\nR2 vdd b 1k\n.ends\n".into()),
        _ => None,
    });
    let mut c = one_volt();
    c.place(
        &lib,
        Instance::new("U1", "GP", ["in", "gnd"]).with_variant("vendor"),
    )
    .unwrap();
    c.place(&lib, Instance::new("U2", "Q", ["in", "gnd"]))
        .unwrap();
    c.place(
        &lib,
        Instance::new("U3", "Q", ["in", "gnd"]).with_variant("vendor"),
    )
    .unwrap();
    let nets: Vec<_> = c.blocks["Q"].variants["vendor"]
        .components
        .iter()
        .flat_map(|e| {
            e.nodes()
                .iter()
                .map(|n| n.as_str().to_string())
                .collect::<Vec<_>>()
        })
        .collect();
    assert!(!nets.contains(&"vdd".to_string()), "{nets:?}");
    // 2 kΩ, 1 kΩ and 2 kΩ in parallel across 1 V: no net shared between them.
    let op = solve_op(&c).unwrap();
    assert!((op.current("V1").unwrap() + 2e-3).abs() < 1e-9);
}

#[test]
fn a_module_variant_reads_only_the_models_it_places() {
    let mut lib = Library::new();
    lib.load_str(
        r#"
format = "0.1"
[part]
name = "P"
pins = ["A", "B"]
default_variant = "vendor"
[variants.ideal]
[[variants.ideal.body]]
type = "resistor"
id = "R"
nodes = ["A", "B"]
resistance = 1000.0
[variants.vendor]
subckt = { file = "missing.lib", name = "X", pins = ["A", "B"] }
"#,
    )
    .unwrap();
    lib.load_str(
        r#"
format = "0.1"
[module]
name = "M"
pins = ["A", "B"]
[[instances]]
id = "U1"
block = "P"
nodes = ["A", "B"]
[variants.alt]
[[variants.alt.body]]
type = "resistor"
id = "R"
nodes = ["A", "B"]
resistance = 2000.0
"#,
    )
    .unwrap();
    let mut c = one_volt();
    c.place(
        &lib,
        Instance::new("M1", "M", ["in", "gnd"]).with_variant("alt"),
    )
    .unwrap();
    let op = solve_op(&c).unwrap();
    assert!((op.current("V1").unwrap() + 0.5e-3).abs() < 1e-9);
}
