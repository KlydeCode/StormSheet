//! Import of SPICE `.model` cards (the `.lib` / `.mod` files manufacturers publish) as parts.

use crate::{Kind, VT};

/// One `.model` card turned into a part.
#[derive(Clone, Debug, PartialEq)]
pub struct SpiceModel {
    pub name: String,
    pub kind: Kind,
    /// Parameters of the card that are not simulated (e.g. CJO, TF, mfg), upper-case, in card order.
    pub ignored: Vec<String>,
}

/// Parse SPICE model text: one entry per `.model` card (Ok) and per card or construct that cannot be
/// imported (Err: French message with its line number), in file order. Handles `+` continuation
/// lines, `*` / `;` / `$` comments, any case, SI suffixes (f p n u m k meg g t, units after them
/// ignored), parameters with or without parentheses and commas. Types: D, NPN, PNP, NMOS, PMOS,
/// VDMOS (`pchan` flag), NJF, PJF. `.subckt` blocks are reported and skipped.
pub fn parse_spice_models(text: &str) -> Vec<Result<SpiceModel, String>> {
    // Logical lines (number of their first physical line), comments removed, continuations joined.
    let mut lines: Vec<(usize, String)> = vec![];
    for (i, raw) in text.lines().enumerate() {
        let l = raw.split([';', '$']).next().unwrap_or("").trim();
        if l.is_empty() || l.starts_with('*') {
            continue;
        }
        match (l.strip_prefix('+'), lines.last_mut()) {
            (Some(rest), Some(last)) => {
                last.1.push(' ');
                last.1.push_str(rest);
            }
            _ => lines.push((i + 1, l.to_string())),
        }
    }
    let mut out = vec![];
    let mut in_subckt = false;
    for (no, l) in lines {
        let lower = l.to_ascii_lowercase();
        if in_subckt {
            in_subckt = !lower.starts_with(".ends");
        } else if lower.starts_with(".subckt") {
            in_subckt = true;
            let name = l.split_whitespace().nth(1).unwrap_or("?");
            out.push(Err(format!("ligne {no} : sous-circuit {name} non pris en charge (seules les cartes .model sont importées)")));
        } else if lower.starts_with(".model") {
            out.push(model(no, &l));
        }
    }
    out
}

/// εox of SiO2 (F/m): KP = UO·εox/TOX when a card gives the mobility instead of KP.
const EPS_OX: f64 = 3.9 * 8.854e-12;

fn model(no: usize, line: &str) -> Result<SpiceModel, String> {
    let spaced: String = line.chars().map(|c| if matches!(c, '(' | ')' | ',') { ' ' } else { c }).collect::<String>().replace('=', " = ");
    let t: Vec<&str> = spaced.split_whitespace().collect();
    let (Some(&name), Some(ty)) = (t.get(1), t.get(2).map(|s| s.to_ascii_uppercase())) else {
        return Err(format!("ligne {no} : carte .model incomplète"));
    };
    // Numeric parameters, and everything else (text values, flags) straight into `ignored`.
    let (mut params, mut flags, mut ignored) = (vec![], vec![], vec![]);
    let mut i = 3;
    while i < t.len() {
        let key = t[i].to_ascii_uppercase();
        if t.get(i + 1) == Some(&"=") {
            match t.get(i + 2).and_then(|v| spice_num(v)) {
                Some(v) => params.push((key, v)),
                None => ignored.push(key),
            }
            i += 3;
        } else {
            flags.push(key);
            i += 1;
        }
    }
    let mut used = vec![false; params.len()];
    let mut get = |k: &str| {
        let j = params.iter().position(|(n, _)| n == k)?;
        used[j] = true;
        Some(params[j].1)
    };
    let kind = match ty.as_str() {
        "D" => {
            let (is, n, rs) = (get("IS").unwrap_or(1e-14), get("N").unwrap_or(1.0), get("RS").unwrap_or(0.0));
            let ibv = get("IBV").unwrap_or(1e-3);
            // `Kind::Diode` carries 1 mA at bv: move BV so the card's IBV flows at its BV.
            let bv = get("BV").map_or(0.0, |bv| bv - n * VT * (ibv / 1e-3).ln());
            Kind::Diode { is, n, rs, bv }
        }
        "NPN" | "PNP" => {
            let (beta, is, br) = (get("BF").unwrap_or(100.0), get("IS").unwrap_or(1e-16), get("BR").unwrap_or(1.0));
            let vaf = get("VAF").or_else(|| get("VA")).unwrap_or(0.0);
            if ty == "NPN" { Kind::Npn { beta, is, br, vaf } } else { Kind::Pnp { beta, is, br, vaf } }
        }
        "NMOS" | "PMOS" => {
            let kp = match get("KP") {
                Some(kp) => kp,
                None => match (params.iter().any(|p| p.0 == "UO"), params.iter().any(|p| p.0 == "TOX")) {
                    (true, true) => get("UO").unwrap() * 1e-4 * EPS_OX / get("TOX").unwrap(),
                    _ => 2e-5,
                },
            };
            // W and L are instance parameters (default 100 µm each) that some cards carry.
            let k = kp * get("W").unwrap_or(1e-4) / get("L").unwrap_or(1e-4);
            let (vth, lambda) = (get("VTO").unwrap_or(0.0), get("LAMBDA").unwrap_or(0.0));
            if ty == "NMOS" { Kind::NMos { vth, k, lambda } } else { Kind::PMos { vth, k, lambda } }
        }
        "VDMOS" => {
            // Power MOSFET card (LTspice/ngspice): level-1 channel with KP = k (no W/L).
            let (vto, k, lambda) = (get("VTO").unwrap_or(0.0), get("KP").unwrap_or(1.0), get("LAMBDA").unwrap_or(0.0));
            if let Some(j) = flags.iter().position(|f| f == "PCHAN") {
                flags.remove(j);
                Kind::PMos { vth: -vto.abs(), k, lambda }
            } else {
                Kind::NMos { vth: vto, k, lambda }
            }
        }
        "NJF" | "PJF" => {
            // Shichman-Hodges: IDSS = BETA·VTO²; VTO is negative for both polarities in SPICE.
            let (vto, beta) = (get("VTO").unwrap_or(-2.0), get("BETA").unwrap_or(1e-4));
            let idss = beta * vto * vto;
            if ty == "NJF" { Kind::NJfet { idss, vp: vto } } else { Kind::PJfet { idss, vp: -vto } }
        }
        other => return Err(format!("ligne {no} : modèle {name} de type {other} non pris en charge (types gérés : D, NPN, PNP, NMOS, PMOS, VDMOS, NJF, PJF)")),
    };
    let unused = params.iter().zip(&used).filter(|(_, u)| !**u).map(|(p, _)| p.0.clone());
    ignored.extend(unused.chain(flags));
    Ok(SpiceModel { name: name.to_string(), kind, ignored })
}

/// SPICE number: a float followed by an optional scale suffix (case-insensitive: f p n u/µ m k meg
/// g t, mil); letters after it are units and ignored ("10pF", "4.7kOhm"). None for text.
fn spice_num(s: &str) -> Option<f64> {
    let end = (1..=s.len()).rev().find(|&i| s.is_char_boundary(i) && s[..i].parse::<f64>().is_ok_and(f64::is_finite))?;
    let v: f64 = s[..end].parse().ok()?;
    let rest = s[end..].to_lowercase();
    let scale = if rest.starts_with("meg") {
        1e6
    } else if rest.starts_with("mil") {
        25.4e-6
    } else {
        match rest.chars().next() {
            Some('f') => 1e-15,
            Some('p') => 1e-12,
            Some('n') => 1e-9,
            Some('u' | 'µ' | 'μ') => 1e-6,
            Some('m') => 1e-3,
            Some('k') => 1e3,
            Some('g') => 1e9,
            Some('t') => 1e12,
            _ => 1.0,
        }
    };
    Some(v * scale)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Real manufacturer cards, as published (NXP 1N4148, Philips 2N2222 and BC547B, the IRF540
    /// level-3 card of the classic SPICE libraries, an LTspice VDMOS card).
    const LIB: &str = "\
* Diodes
.MODEL 1N4148 D(IS=4.352E-9 N=1.906 BV=110 IBV=0.0001 RS=0.6458 CJO=7.048E-13
+ VJ=0.869 M=0.03 FC=0.5 TT=3.48E-9 EG=1.11 XTI=3 KF=0 AF=1)
.model 2N2222 NPN(IS=1E-14 VAF=100 BF=200 IKF=0.3 XTB=1.5 BR=3 CJC=8E-12 CJE=25E-12 TR=100E-9 TF=400E-12 ITF=1 VTF=2 XTF=3 RB=10 RC=.3 RE=.2 Vceo=30 Icrating=800m mfg=Philips)
.MODEL BC547B NPN(IS=2.39E-14 NF=1.008 ISE=3.545E-15 NE=1.541 BF=294.3 IKF=0.1357 ; Philips
+ VAF=63.2 NR=1.004 ISC=6.272E-14 NC=1.243 BR=7.946 IKR=0.1144 VAR=25.9 RB=1
* a comment inside a card
+ IRB=1.00E-06 RBM=1 RE=0.4683 RC=0.85 XTB=0 EG=1.11 XTI=3 CJE=1.358E-11 VJE=0.65
+ MJE=0.3279 TF=4.391E-10 XTF=120 VTF=2.643 ITF=0.7495 PTF=0 CJC=3.728E-12 VJC=0.3997
+ MJC=0.2955 XCJC=0.6193 TR=1.00E-32 CJS=0 VJS=0.75 MJS=0.333 FC=0.9579)
.model IRF540 NMOS(Level=3 Gamma=0 Delta=0 Eta=0 Theta=0 Kappa=0.2 Vmax=0 Xj=0 Tox=100n Uo=600 Phi=.6
+ Rs=.03 Kp=20.53u W=.68 L=2u Vto=3.879 Rd=17.6m Rds=444.4K Cbd=2.35n Pb=.8 Mj=.5 Fc=.5 Cgso=1.437n
+ Cgdo=233.6p Rg=5.643 Is=1.912p N=1 Tt=145n)
.model IRF9540 VDMOS(pchan Rg=3 Vto=-3.7 Kp=5 Lambda=.01 Cgs=1.2n mfg=Vishay)
.SUBCKT LM358 1 2 3 4 5
Q1 1 2 3 QX
.model QX NPN(BF=50)
.ENDS
.model J2N3819 NJF(Beta=1.304m Betatce=-.5 Rd=1 Rs=1 Lambda=2.25m Vto=-3)
.model SW1 SW(Ron=1 Roff=1meg)
";

    fn get(name: &str) -> SpiceModel {
        parse_spice_models(LIB).into_iter().flatten().find(|m| m.name == name).unwrap_or_else(|| panic!("{name} missing"))
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-9 * b.abs()
    }

    #[test]
    fn manufacturer_cards() {
        let d = get("1N4148");
        let Kind::Diode { is, n, rs, bv } = d.kind else { panic!("{:?}", d.kind) };
        assert!(close(is, 4.352e-9) && close(n, 1.906) && close(rs, 0.6458), "{:?}", d.kind);
        // IBV 100 µA at 110 V ⇒ 1 mA a little higher.
        assert!((bv - (110.0 + 1.906 * VT * 10f64.ln())).abs() < 1e-9, "{bv}");
        assert_eq!(d.ignored, ["CJO", "VJ", "M", "FC", "TT", "EG", "XTI", "KF", "AF"]);

        let q = get("2N2222");
        assert_eq!(q.kind, Kind::Npn { beta: 200.0, is: 1e-14, br: 3.0, vaf: 100.0 });
        assert!(q.ignored.contains(&"MFG".to_string()) && q.ignored.contains(&"ICRATING".to_string()));

        let q = get("BC547B");
        let Kind::Npn { beta, is, br, vaf } = q.kind else { panic!() };
        assert!(close(beta, 294.3) && close(is, 2.39e-14) && close(br, 7.946) && close(vaf, 63.2));
        assert!(q.ignored.contains(&"FC".to_string()) && q.ignored.contains(&"NF".to_string()), "continuations after a comment line");

        let m = get("IRF540");
        let Kind::NMos { vth, k, lambda } = m.kind else { panic!() };
        assert!(close(vth, 3.879) && close(k, 20.53e-6 * 0.68 / 2e-6) && lambda == 0.0, "{:?}", m.kind);
        assert!(m.ignored.contains(&"LEVEL".to_string()) && m.ignored.contains(&"UO".to_string()));

        assert_eq!(get("IRF9540").kind, Kind::PMos { vth: -3.7, k: 5.0, lambda: 0.01 });
        let Kind::NJfet { idss, vp } = get("J2N3819").kind else { panic!() };
        assert!(close(idss, 1.304e-3 * 9.0) && vp == -3.0);
    }

    #[test]
    fn errors_are_reported_in_order() {
        let r = parse_spice_models(LIB);
        let errs: Vec<&String> = r.iter().filter_map(|x| x.as_ref().err()).collect();
        assert_eq!(errs.len(), 2, "{errs:?}");
        assert!(errs[0].contains("LM358") && errs[0].starts_with("ligne 15"), "{}", errs[0]);
        assert!(errs[1].contains("SW1") && errs[1].contains(" SW "), "{}", errs[1]);
        assert!(!r.iter().flatten().any(|m| m.name == "QX"), "models inside a subcircuit are skipped");
        assert_eq!(r.len(), 8);
    }

    #[test]
    fn numbers_and_syntax_variants() {
        for (s, v) in [("1e-14", 1e-14), ("2.52n", 2.52e-9), (".568", 0.568), ("1meg", 1e6), ("1MEG", 1e6), ("10pF", 10e-12), ("4.7kOhm", 4.7e3), ("3u", 3e-6), ("2µ", 2e-6), ("1.5", 1.5), ("5m", 5e-3), ("1g", 1e9), ("-3.7", -3.7), ("1mil", 25.4e-6)] {
            assert!(close(spice_num(s).unwrap(), v), "{s}");
        }
        assert_eq!(spice_num("OnSemi"), None);
        assert_eq!(spice_num("inf"), None);
        // No parentheses, commas, spaces around '=', lower-case keyword.
        let r = parse_spice_models(".model dx d is = 1e-12, n=2 rs=1 foo\n");
        assert_eq!(r, vec![Ok(SpiceModel { name: "dx".into(), kind: Kind::Diode { is: 1e-12, n: 2.0, rs: 1.0, bv: 0.0 }, ignored: vec!["FOO".into()] })]);
        assert!(parse_spice_models(".model\n").first().is_some_and(|e| e.is_err()));
        // Card without parameters: SPICE defaults.
        assert_eq!(parse_spice_models(".MODEL QD PNP").pop().unwrap().unwrap().kind, Kind::Pnp { beta: 100.0, is: 1e-16, br: 1.0, vaf: 0.0 });
    }
}
