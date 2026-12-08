//! SI-prefix parsing/formatting for property fields ("4.7k", "100n", "2.2µ").

const UNITS: [&str; 12] = ["Ω", "ohm", "V", "A", "F", "H", "Hz", "W", "s", "S", "%", "°"];

/// Parse "4.7k", "100n", "1M", "2.2µ", "2.2u", "1meg", "10kΩ", "1e-3"... Unit suffix optional.
pub fn parse_si(s: &str) -> Option<f64> {
    let s = s.trim().replace(',', ".");
    let b: Vec<char> = s.chars().collect();
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        let exp_ok = matches!(c, 'e' | 'E')
            && i > 0
            && b.get(i + 1).is_some_and(|n| n.is_ascii_digit() || ((*n == '-' || *n == '+') && b.get(i + 2).is_some_and(|d| d.is_ascii_digit())));
        if c.is_ascii_digit() || c == '.' || ((c == '-' || c == '+') && (i == 0 || matches!(b[i - 1], 'e' | 'E'))) || exp_ok {
            i += 1;
        } else {
            break;
        }
    }
    let num: f64 = b[..i].iter().collect::<String>().parse().ok()?;
    let rest: String = b[i..].iter().collect::<String>().trim().to_string();
    let (mult, unit) = if rest.to_lowercase().starts_with("meg") {
        (1e6, rest[3..].to_string())
    } else {
        let mut ch = rest.chars();
        let mult = match ch.next() {
            Some('f') => 1e-15,
            Some('p') => 1e-12,
            Some('n') => 1e-9,
            Some('u' | 'µ' | 'μ') => 1e-6,
            Some('m') => 1e-3,
            Some('k' | 'K') => 1e3,
            Some('M') => 1e6,
            Some('G') => 1e9,
            _ => 1.0,
        };
        if mult == 1.0 { (1.0, rest.clone()) } else { (mult, ch.as_str().to_string()) }
    };
    if !unit.is_empty() && !UNITS.contains(&unit.as_str()) {
        return None;
    }
    let v = num * mult;
    v.is_finite().then_some(v)
}

/// Editable value: 3 significant digits, trailing zeros dropped, round-trips through `parse_si`:
/// `format_si(4700.0, "Ω") == "4.7kΩ"`.
pub fn format_si(v: f64, unit: &str) -> String {
    if !v.is_finite() {
        return format!("—{unit}");
    }
    if v == 0.0 {
        return format!("0{unit}");
    }
    let mut exp = ((v.abs().log10() / 3.0).floor() as i32 * 3).clamp(-15, 9);
    let mut m = v / 10f64.powi(exp);
    let round = |m: f64| {
        let d = if m.abs() >= 100.0 { 0 } else if m.abs() >= 10.0 { 1 } else { 2 };
        format!("{m:.d$}")
    };
    let mut s = round(m);
    if s.trim_start_matches('-').parse::<f64>().is_ok_and(|x| x >= 1000.0) && exp < 9 {
        exp += 3;
        m /= 1000.0;
        s = round(m);
    }
    if s.contains('.') {
        s = s.trim_end_matches('0').trim_end_matches('.').to_string();
    }
    let p = match exp {
        -15 => "f",
        -12 => "p",
        -9 => "n",
        -6 => "µ",
        -3 => "m",
        3 => "k",
        6 => "M",
        9 => "G",
        _ => "",
    };
    format!("{s}{p}{unit}")
}

/// Measurement readout (scopes, overlay): 3 significant digits, fixed decimals and a space,
/// so values keep their width while they change: `1.50 kHz`. Editable fields use `format_si`.
pub fn fmt_si(v: f64, unit: &str) -> String {
    if !v.is_finite() {
        return format!("— {unit}");
    }
    if v.abs() < 1e-12 {
        // below 1 p: numerical residue (e.g. 0.02 pV on a cursor), not a measurement
        return format!("0 {unit}");
    }
    const P: [&str; 8] = ["p", "n", "µ", "m", "", "k", "M", "G"];
    let e = ((v.abs().log10() / 3.0).floor() as i32).clamp(-4, 3);
    let mut s = v / 10f64.powi(3 * e);
    let mut idx = (e + 4) as usize;
    if s.abs() >= 999.5 && idx < 7 {
        s /= 1000.0;
        idx += 1;
    }
    let dec = if s.abs() < 9.995 { 2 } else if s.abs() < 99.95 { 1 } else { 0 };
    format!("{s:.dec$} {}{unit}", P[idx])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses() {
        assert_eq!(parse_si("4.7k"), Some(4700.0));
        assert!((parse_si("100n").unwrap() - 1e-7).abs() < 1e-20);
        assert_eq!(parse_si("1M"), Some(1e6));
        assert_eq!(parse_si("1meg"), Some(1e6));
        assert!((parse_si("2.2µ").unwrap() - 2.2e-6).abs() < 1e-18);
        assert!((parse_si("2,2u").unwrap() - 2.2e-6).abs() < 1e-18);
        assert_eq!(parse_si("10kΩ"), Some(10_000.0));
        assert_eq!(parse_si("1e3"), Some(1000.0));
        assert_eq!(parse_si("-5"), Some(-5.0));
        assert_eq!(parse_si("5 V"), Some(5.0));
        assert_eq!(parse_si("50%"), Some(50.0));
        assert_eq!(parse_si("abc"), None);
        assert_eq!(parse_si("4.7x"), None);
        assert_eq!(parse_si(""), None);
    }

    #[test]
    fn formats_and_roundtrips() {
        assert_eq!(format_si(4700.0, "Ω"), "4.7kΩ");
        assert_eq!(format_si(1e-7, "F"), "100nF");
        assert_eq!(format_si(1e6, "Ω"), "1MΩ");
        assert_eq!(format_si(2.2e-6, "F"), "2.2µF");
        assert_eq!(format_si(0.0, "V"), "0V");
        assert_eq!(format_si(0.001, "A"), "1mA");
        assert_eq!(format_si(999.9, "Ω"), "1kΩ");
        assert_eq!(format_si(-5.0, "V"), "-5V");
        assert_eq!(fmt_si(1500.0, "Hz"), "1.50 kHz");
        assert_eq!(fmt_si(0.0047, "V"), "4.70 mV");
        assert_eq!(fmt_si(0.0, "V"), "0 V");
        for v in [1.0, 4700.0, 2.2e-6, 1e-14, 5.1, 1e5] {
            let r = parse_si(&format_si(v, "Ω")).unwrap();
            assert!((r - v).abs() <= v.abs() * 0.01, "{v} -> {r}");
        }
    }
}
