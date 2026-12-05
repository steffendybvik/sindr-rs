//! `.param` expression evaluator (arithmetic, functions, comparisons, `?:`) with lexical scoping.
//!
//! Operates on the [`ParamExpr`](crate::spice::ast::ParamExpr) AST shaped by the
//! grammar. Pure: takes a [`ParamScope`] (a stack of frames) and folds
//! the expression to an `f64`. The grammar layer is responsible for
//! turning failures into [`crate::spice::SpiceParseError`]s with proper spans;
//! at this layer we surface a small private [`EvalError`].
//!
//! Scoping rules:
//! - `ParamScope` is a stack of `HashMap<String, f64>` frames. Lookup
//!   walks innermost-outward, so an inner-frame definition shadows an
//!   outer one (subcircuit instance overrides outer params).
//! - Within a single `.param` list, forward references resolve via a
//!   topological-sort dependency walk before evaluation. References to
//!   outer-scope names are resolved through `scope.get` and are not part
//!   of the dep graph. Cycles among the bindings raise
//!   [`EvalError::Circular`].

use std::collections::{HashMap, HashSet};

use miette::NamedSource;

use crate::spice::ast::{BinOp, LogicOp, ParamExpr};
use crate::spice::error::SpiceParseError;

/// Lexically-scoped parameter table. Push a new frame when entering a
/// `.subckt` instantiation; pop it when leaving.
#[derive(Debug, Default)]
pub(crate) struct ParamScope {
    frames: Vec<HashMap<String, f64>>,
}

impl ParamScope {
    /// New scope with one empty top-level frame.
    pub fn new() -> Self {
        Self {
            frames: vec![HashMap::new()],
        }
    }

    /// Push an empty frame (entering a nested instance).
    pub fn push_scope(&mut self) {
        self.frames.push(HashMap::new());
    }

    /// Pop the innermost frame. No-op if only one frame remains.
    pub fn pop_scope(&mut self) {
        if self.frames.len() > 1 {
            self.frames.pop();
        }
    }

    /// Define `name = value` in the innermost frame, shadowing any
    /// outer-frame definition.
    pub fn define(&mut self, name: &str, value: f64) {
        if let Some(top) = self.frames.last_mut() {
            top.insert(name.to_string(), value);
        }
    }

    /// Look up `name`, walking frames innermost-outward.
    pub fn get(&self, name: &str) -> Option<f64> {
        for frame in self.frames.iter().rev() {
            if let Some(v) = frame.get(name) {
                return Some(*v);
            }
        }
        None
    }

    /// Flatten every frame into a single map. Inner frames shadow outer
    /// (innermost wins, matching `get`'s lookup order). Used by the
    /// flattener to capture the scope visible at expansion time so the
    /// build pass can evaluate `ParamExpr` without re-walking the
    /// hierarchy.
    pub fn snapshot_flat(&self) -> HashMap<String, f64> {
        let mut out = HashMap::new();
        for frame in self.frames.iter() {
            for (k, v) in frame {
                out.insert(k.clone(), *v);
            }
        }
        out
    }
}

/// Errors raised by [`eval`] / [`eval_param_list`]. Lifted to
/// [`crate::spice::SpiceParseError`] by the grammar layer with proper spans.
#[derive(Debug, PartialEq)]
pub(crate) enum EvalError {
    /// Reference to a parameter name that is not in scope.
    UndefinedParam(String),
    /// `x / 0` at runtime.
    DivByZero,
    /// Cyclic dependencies among bindings in the same `.param` list.
    Circular(Vec<String>),
    /// A function with no real value at its arguments (`sqrt(-1)`), which
    /// ngspice refuses too.
    NotReal(&'static str),
    /// A function that is infinite at its arguments: too large for a
    /// number (`exp(800)`) or at a pole (`ln(0)`).
    Infinite(&'static str),
}

/// Lift an [`EvalError`] to a [`SpiceParseError`], preserving the variant so
/// callers get a precise diagnostic (undefined-parameter, circular-reference)
/// rather than a generic syntax error. `src_name` names the synthetic miette
/// source shown in diagnostics (e.g. `"<build>"`, `"<param>"`); param
/// expressions reach this layer without per-node spans, so the span is a
/// zero-width placeholder.
pub(crate) fn eval_error_to_parse_error(e: EvalError, src_name: &str) -> SpiceParseError {
    let src = NamedSource::new(src_name, String::new());
    let bad_span = (0, 0).into();
    match e {
        EvalError::UndefinedParam(name) => SpiceParseError::UndefinedParam {
            name,
            src,
            bad_span,
        },
        EvalError::DivByZero => SpiceParseError::Syntax {
            message: "division by zero in parameter expression".to_string(),
            src,
            bad_span,
        },
        EvalError::Circular(cycle) => SpiceParseError::CircularParam {
            cycle,
            src,
            bad_span,
        },
        EvalError::Infinite(func) => SpiceParseError::Syntax {
            message: format!("`{func}` is infinite at its arguments in a parameter expression"),
            src,
            bad_span,
        },
        EvalError::NotReal(func) => SpiceParseError::Syntax {
            message: format!(
                "`{func}` has no real value at its arguments in a parameter expression"
            ),
            src,
            bad_span,
        },
    }
}

/// Evaluate a single expression against `scope`.
pub(crate) fn eval(expr: &ParamExpr, scope: &ParamScope) -> Result<f64, EvalError> {
    match expr {
        ParamExpr::Number(f) => Ok(*f),
        ParamExpr::Ref(name) => scope
            .get(name)
            .ok_or_else(|| EvalError::UndefinedParam(name.clone())),
        ParamExpr::Neg(inner) => Ok(-eval(inner, scope)?),
        ParamExpr::Pow(base, exp) => Ok(eval(base, scope)?.powf(eval(exp, scope)?)),
        ParamExpr::Call(func, args) => {
            let x = args
                .iter()
                .map(|a| eval(a, scope))
                .collect::<Result<Vec<_>, _>>()?;
            let v = match func {
                // ngspice's `.param` pwr is |x|^y; its B-source pwr keeps x's sign.
                crate::expression::Func::Pwr => x[0].abs().powf(x[1]),
                _ => crate::expression::call(*func, &x),
            };
            if v.is_finite() || x.iter().any(|a| !a.is_finite()) {
                Ok(v)
            } else if v.is_nan() {
                Err(EvalError::NotReal(func.name()))
            } else {
                Err(EvalError::Infinite(func.name()))
            }
        }
        ParamExpr::Logic(l, op, r) => {
            let (a, b) = (eval(l, scope)?, eval(r, scope)?);
            let truth = match op {
                LogicOp::Eq => a == b,
                LogicOp::Ne => a != b,
                LogicOp::Lt => a < b,
                LogicOp::Le => a <= b,
                LogicOp::Gt => a > b,
                LogicOp::Ge => a >= b,
                LogicOp::And => a != 0.0 && b != 0.0,
                LogicOp::Or => a != 0.0 || b != 0.0,
            };
            Ok(f64::from(u8::from(truth)))
        }
        ParamExpr::Not(inner) => Ok(f64::from(u8::from(eval(inner, scope)? == 0.0))),
        // Only the branch taken is evaluated, so the other may divide by 0.
        ParamExpr::Cond(c, a, b) => {
            if eval(c, scope)? != 0.0 {
                eval(a, scope)
            } else {
                eval(b, scope)
            }
        }
        ParamExpr::BinOp(l, op, r) => {
            let lv = eval(l, scope)?;
            let rv = eval(r, scope)?;
            match op {
                BinOp::Add => Ok(lv + rv),
                BinOp::Sub => Ok(lv - rv),
                BinOp::Mul => Ok(lv * rv),
                BinOp::Div => {
                    if rv == 0.0 {
                        Err(EvalError::DivByZero)
                    } else {
                        Ok(lv / rv)
                    }
                }
            }
        }
    }
}

/// Evaluate a list of `(name, expr)` pairs and define each into the
/// innermost frame of `scope`. Forward references within the list are
/// supported (we run a topological sort on the dependency graph first).
/// Cycles among list members raise [`EvalError::Circular`].
pub(crate) fn eval_param_list(
    bindings: &[(String, ParamExpr)],
    scope: &mut ParamScope,
) -> Result<(), EvalError> {
    if bindings.is_empty() {
        return Ok(());
    }

    // Collect names defined in this list (later wins on duplicates — the
    // grammar should reject those, but keep last-write semantics safe).
    let mut name_to_idx: HashMap<&str, usize> = HashMap::new();
    for (i, (name, _)) in bindings.iter().enumerate() {
        name_to_idx.insert(name.as_str(), i);
    }

    // Build dependency graph: edge i -> j means binding i depends on
    // binding j (i.e. expr_i references name_j defined in this list).
    let n = bindings.len();
    let mut deps: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (i, (_, expr)) in bindings.iter().enumerate() {
        let mut refs = HashSet::new();
        collect_refs(expr, &mut refs);
        for r in refs {
            if let Some(&j) = name_to_idx.get(r.as_str()) {
                if i != j {
                    deps[i].push(j);
                }
            }
        }
    }

    // Kahn's algorithm: build in-degrees on the *dependents* side.
    // dependents[j] = list of i that need j to be evaluated first.
    let mut dependents: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut in_degree: Vec<usize> = vec![0; n];
    for i in 0..n {
        for &j in &deps[i] {
            dependents[j].push(i);
            in_degree[i] += 1;
        }
    }

    let mut ready: Vec<usize> = (0..n).filter(|&i| in_degree[i] == 0).collect();
    let mut order: Vec<usize> = Vec::with_capacity(n);
    while let Some(i) = ready.pop() {
        order.push(i);
        for &k in &dependents[i] {
            in_degree[k] -= 1;
            if in_degree[k] == 0 {
                ready.push(k);
            }
        }
    }

    if order.len() != n {
        // Whatever is left in non-zero in-degree forms a cycle.
        let cycle: Vec<String> = (0..n)
            .filter(|i| in_degree[*i] > 0)
            .map(|i| bindings[i].0.clone())
            .collect();
        return Err(EvalError::Circular(cycle));
    }

    for i in order {
        let (name, expr) = &bindings[i];
        let v = eval(expr, scope)?;
        scope.define(name, v);
    }
    Ok(())
}

/// Walk `expr` collecting every `Ref` name into `out`.
fn collect_refs(expr: &ParamExpr, out: &mut HashSet<String>) {
    match expr {
        ParamExpr::Number(_) => {}
        ParamExpr::Ref(name) => {
            out.insert(name.clone());
        }
        ParamExpr::Neg(inner) | ParamExpr::Not(inner) => collect_refs(inner, out),
        ParamExpr::Call(_, args) => args.iter().for_each(|a| collect_refs(a, out)),
        ParamExpr::Logic(l, _, r) => {
            collect_refs(l, out);
            collect_refs(r, out);
        }
        ParamExpr::Cond(c, a, b) => {
            collect_refs(c, out);
            collect_refs(a, out);
            collect_refs(b, out);
        }
        ParamExpr::Pow(a, b) => {
            collect_refs(a, out);
            collect_refs(b, out);
        }
        ParamExpr::BinOp(l, _, r) => {
            collect_refs(l, out);
            collect_refs(r, out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn n(x: f64) -> ParamExpr {
        ParamExpr::Number(x)
    }
    fn r(name: &str) -> ParamExpr {
        ParamExpr::Ref(name.to_string())
    }
    fn add(a: ParamExpr, b: ParamExpr) -> ParamExpr {
        ParamExpr::BinOp(Box::new(a), BinOp::Add, Box::new(b))
    }
    fn mul(a: ParamExpr, b: ParamExpr) -> ParamExpr {
        ParamExpr::BinOp(Box::new(a), BinOp::Mul, Box::new(b))
    }
    fn pow(a: ParamExpr, b: ParamExpr) -> ParamExpr {
        ParamExpr::Pow(Box::new(a), Box::new(b))
    }

    #[test]
    fn literal_number() {
        let s = ParamScope::new();
        assert_eq!(eval(&n(1.5), &s).unwrap(), 1.5);
    }

    #[test]
    fn ref_hit() {
        let mut s = ParamScope::new();
        s.define("r_base", 1000.0);
        assert_eq!(eval(&r("r_base"), &s).unwrap(), 1000.0);
    }

    #[test]
    fn ref_miss_returns_undefined() {
        let s = ParamScope::new();
        assert_eq!(
            eval(&r("nope"), &s),
            Err(EvalError::UndefinedParam("nope".to_string()))
        );
    }

    #[test]
    fn arithmetic_expression() {
        // (1k + 2k) * 2 = 6000
        let s = ParamScope::new();
        let expr = mul(add(n(1000.0), n(2000.0)), n(2.0));
        assert_eq!(eval(&expr, &s).unwrap(), 6000.0);
    }

    #[test]
    fn pow_right_assoc() {
        // 2 ^ (3 ^ 2) = 2 ^ 9 = 512
        // The evaluator follows the tree's shape; `{2^(3^2)}` parses to it.
        let s = ParamScope::new();
        let expr = pow(n(2.0), pow(n(3.0), n(2.0)));
        assert_eq!(eval(&expr, &s).unwrap(), 512.0);
    }

    #[test]
    fn forward_ref_within_list() {
        let mut s = ParamScope::new();
        let bindings = vec![("a".to_string(), r("b")), ("b".to_string(), n(7.0))];
        eval_param_list(&bindings, &mut s).unwrap();
        assert_eq!(s.get("a"), Some(7.0));
        assert_eq!(s.get("b"), Some(7.0));
    }

    #[test]
    fn circular_bindings_detected() {
        let mut s = ParamScope::new();
        let bindings = vec![("a".to_string(), r("b")), ("b".to_string(), r("a"))];
        match eval_param_list(&bindings, &mut s) {
            Err(EvalError::Circular(names)) => {
                assert!(names.contains(&"a".to_string()));
                assert!(names.contains(&"b".to_string()));
            }
            other => panic!("expected Circular, got {other:?}"),
        }
    }

    #[test]
    fn nested_scope_lookup_and_pop() {
        let mut s = ParamScope::new();
        s.define("vcc", 5.0);
        s.push_scope();
        s.define("gain", 100.0);
        let expr = add(r("vcc"), r("gain"));
        assert_eq!(eval(&expr, &s).unwrap(), 105.0);
        s.pop_scope();
        assert_eq!(
            eval(&r("gain"), &s),
            Err(EvalError::UndefinedParam("gain".to_string()))
        );
    }

    #[test]
    fn instance_override_shadows_outer() {
        let mut s = ParamScope::new();
        s.define("r_load", 1000.0);
        s.push_scope();
        s.define("r_load", 2000.0);
        assert_eq!(s.get("r_load"), Some(2000.0));
        s.pop_scope();
        assert_eq!(s.get("r_load"), Some(1000.0));
    }

    #[test]
    fn div_by_zero_surfaces() {
        let s = ParamScope::new();
        let expr = ParamExpr::BinOp(Box::new(n(1.0)), BinOp::Div, Box::new(n(0.0)));
        assert_eq!(eval(&expr, &s), Err(EvalError::DivByZero));
    }

    #[test]
    fn outer_ref_not_part_of_dep_graph() {
        // Outer scope defines `vcc`; the .param list refers to it but does
        // not redefine it, so no cycle/dep edge is created.
        let mut s = ParamScope::new();
        s.define("vcc", 12.0);
        let bindings = vec![("v_half".to_string(), mul(r("vcc"), n(0.5)))];
        eval_param_list(&bindings, &mut s).unwrap();
        assert_eq!(s.get("v_half"), Some(6.0));
    }

    mod props {
        use crate::element::VoltageSource;
        use crate::spice::parse_str;
        use crate::CircuitElement;
        use proptest::prelude::*;

        #[derive(Debug, Clone)]
        enum Expr {
            Num(f64),
            Neg(Box<Expr>),
            Bin(Box<Expr>, char, Box<Expr>),
        }

        impl Expr {
            fn value(&self) -> f64 {
                match self {
                    Expr::Num(x) => *x,
                    Expr::Neg(e) => -e.value(),
                    Expr::Bin(a, op, b) => {
                        let (a, b) = (a.value(), b.value());
                        match op {
                            '+' => a + b,
                            '-' => a - b,
                            '*' => a * b,
                            _ => a / b,
                        }
                    }
                }
            }

            fn level(&self) -> u8 {
                match self {
                    Expr::Bin(_, '+' | '-', _) => 1,
                    Expr::Bin(..) => 2,
                    _ => 3,
                }
            }

            fn full_parens(&self) -> String {
                match self {
                    Expr::Num(x) => x.to_string(),
                    Expr::Neg(e) => format!("-({})", e.full_parens()),
                    Expr::Bin(a, op, b) => {
                        format!("({} {op} {})", a.full_parens(), b.full_parens())
                    }
                }
            }

            /// Only the parentheses precedence and left-associativity need.
            /// A right operand at the same level keeps its parentheses:
            /// floating-point `+` and `*` aren't associative either.
            fn minimal(&self) -> String {
                match self {
                    Expr::Num(x) => x.to_string(),
                    Expr::Neg(e) if e.level() == 3 => format!("-{}", e.minimal()),
                    Expr::Neg(e) => format!("-({})", e.minimal()),
                    Expr::Bin(a, op, b) => {
                        let wrap = |e: &Expr, needs: bool| {
                            if needs {
                                format!("({})", e.minimal())
                            } else {
                                e.minimal()
                            }
                        };
                        let lvl = self.level();
                        format!(
                            "{} {op} {}",
                            wrap(a, a.level() < lvl),
                            wrap(b, b.level() <= lvl)
                        )
                    }
                }
            }
        }

        fn expr() -> impl Strategy<Value = Expr> {
            let leaf = (1u32..10_000).prop_map(|n| Expr::Num(f64::from(n) / 100.0));
            leaf.prop_recursive(5, 32, 2, |inner| {
                prop_oneof![
                    inner.clone().prop_map(|e| Expr::Neg(Box::new(e))),
                    (
                        inner.clone(),
                        prop::sample::select(vec!['+', '-', '*', '/']),
                        inner
                    )
                        .prop_map(|(a, op, b)| Expr::Bin(
                            Box::new(a),
                            op,
                            Box::new(b)
                        )),
                ]
            })
        }

        /// Evaluates `text` through `.param` and reads it back off a source.
        fn eval_via_deck(text: &str) -> f64 {
            let deck = format!("* p\n.param p = {{{text}}}\nV1 a 0 {{p}}\nR1 a 0 1k\n.end\n");
            let netlist = parse_str(&deck).unwrap_or_else(|e| panic!("{text}: {e}"));
            match &netlist.circuit.components[0] {
                CircuitElement::VoltageSource(VoltageSource { voltage, .. }) => *voltage,
                other => panic!("expected V1, got {other:?}"),
            }
        }

        fn close(got: f64, want: f64) -> bool {
            (got - want).abs() <= 1e-12 * want.abs().max(1.0)
        }

        proptest! {
            #[test]
            fn fully_parenthesised_matches_f64(e in expr()) {
                let want = e.value();
                prop_assume!(want.is_finite() && want.abs() < 1e12);
                let got = eval_via_deck(&e.full_parens());
                prop_assert!(close(got, want), "{} = {got}, want {want}", e.full_parens());
            }

            #[test]
            fn precedence_and_associativity_match_f64(e in expr()) {
                let want = e.value();
                prop_assume!(want.is_finite() && want.abs() < 1e12);
                let got = eval_via_deck(&e.minimal());
                prop_assert!(close(got, want), "{} = {got}, want {want}", e.minimal());
            }
        }
    }
}
