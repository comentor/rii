//! The compatibility gate: what a device IS (`Facts`), what a release NEEDS (`Requires`), and the one
//! comparison between them. The vocabulary is pixi's: virtual packages (`__glibc`, `__cuda`, `__osx`,
//! `__linux`, as `pixi info --json` lists them) plus a platform and operator-set labels (`l4t`).
//! Docs: docs/rii.md, "The compatibility gate".

use anyhow::{anyhow, bail, Result};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;

/// Names that are pixi virtual packages. For these, a detected list without the name means "the device
/// does not have it"; for any other name (a label like `l4t`) a missing value means "unknown".
const VIRTUAL: [&str; 4] = ["glibc", "cuda", "osx", "linux"];

/// What a device says about itself, in its report.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct Facts {
    /// `linux-64`, `linux-aarch64`, `osx-arm64` … `None`: could not be detected.
    #[serde(default)]
    pub platform: Option<String>,
    /// pixi's virtual packages by pixi's names (`__glibc` → `2.39`). `None`: detection failed, every
    /// virtual package is unknown. `Some`: the complete list, a name that is missing is not present.
    #[serde(default)]
    pub packages: Option<BTreeMap<String, String>>,
    /// Set by the operator (agent flag `--fact`, env `RII_FACTS`, file `<root>/facts.json`): labels such
    /// as `l4t = "36.4"`, and overrides of anything detected (`__cuda`, `platform`), so a test fleet can
    /// fake different devices. A label's value `unknown` hides what was detected.
    #[serde(default)]
    pub set: BTreeMap<String, String>,
    /// How it was found: `pixi 0.84.2` or why detection failed.
    #[serde(default)]
    pub source: String,
}

/// What one fact says about one key.
#[derive(Debug, PartialEq, Clone)]
pub enum Fact {
    Has(String),
    /// A virtual package the device was checked for and does not have.
    Absent,
    Unknown,
}

fn bare(key: &str) -> &str {
    key.strip_prefix("__").unwrap_or(key)
}

impl Facts {
    /// The value of `key` (`cuda`, `__cuda`, `l4t`): what the operator set, else what was detected.
    pub fn get(&self, key: &str) -> Fact {
        let k = bare(key);
        for name in [k.to_string(), format!("__{k}")] {
            if let Some(v) = self.set.get(&name) {
                return if v == "unknown" { Fact::Unknown } else { Fact::Has(v.clone()) };
            }
        }
        if !VIRTUAL.contains(&k) {
            return Fact::Unknown;
        }
        match &self.packages {
            None => Fact::Unknown,
            Some(p) => p.get(&format!("__{k}")).map(|v| Fact::Has(v.clone())).unwrap_or(Fact::Absent),
        }
    }

    pub fn platform(&self) -> Fact {
        match self.set.get("platform") {
            Some(v) => Fact::Has(v.clone()),
            None => self.platform.clone().map(Fact::Has).unwrap_or(Fact::Unknown),
        }
    }

    /// One line for `rii status`: `linux-aarch64 · glibc 2.35 · cuda 11.8 · l4t 36.2 · linux ?`.
    pub fn line(&self) -> String {
        let mut v = vec![match self.platform() {
            Fact::Has(p) => p,
            _ => "platform ?".into(),
        }];
        for k in VIRTUAL {
            match self.get(k) {
                Fact::Has(x) => v.push(format!("{k} {x}")),
                Fact::Unknown => v.push(format!("{k} ?")),
                Fact::Absent => {}
            }
        }
        for (k, x) in &self.set {
            if bare(k) != "platform" && !VIRTUAL.contains(&bare(k)) {
                v.push(format!("{k} {x}"));
            }
        }
        v.join(" · ")
    }

    /// Reads `pixi info --json` (what pixi itself would use to judge this machine).
    pub fn from_pixi_info(json: &str, pixi_version: &str) -> Result<Facts> {
        let v: serde_json::Value = serde_json::from_str(json)?;
        let platform = v["platform"].as_str().map(str::to_string);
        let list = v["virtual_packages"].as_array().ok_or_else(|| anyhow!("pixi info has no virtual_packages"))?;
        let mut packages = BTreeMap::new();
        for p in list.iter().filter_map(|p| p.as_str()) {
            // `name=version=build`
            let mut it = p.split('=');
            if let (Some(n), Some(ver)) = (it.next(), it.next()) {
                packages.insert(n.to_string(), ver.to_string());
            }
        }
        Ok(Facts { platform, packages: Some(packages), set: BTreeMap::new(), source: format!("pixi {pixi_version}") })
    }
}

/// `a=b,c=d` pairs (the flag and the env var) into facts to set; `platform=…`, `l4t=…`, `__cuda=…`.
pub fn parse_set(items: &[String]) -> Result<BTreeMap<String, String>> {
    let mut m = BTreeMap::new();
    for it in items.iter().flat_map(|s| s.split(',')).map(str::trim).filter(|s| !s.is_empty()) {
        let (k, v) = it.split_once('=').ok_or_else(|| anyhow!("fact '{it}': expected name=value"))?;
        if k.is_empty() || v.is_empty() {
            bail!("fact '{it}': expected name=value");
        }
        m.insert(k.trim().to_string(), v.trim().to_string());
    }
    Ok(m)
}

/// What a release needs of a device: `[tool.rii.requires]`, plus what `requirements()` derives.
/// `platform` is a list; every other key is a version spec on the fact of that name:
/// `glibc = ">=2.35"`, `cuda = ">=12"`, `l4t = ">=36"`. A bare version means `>=`; `,` is AND.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct Requires {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub platform: Vec<String>,
    #[serde(flatten)]
    pub specs: BTreeMap<String, String>,
}

impl Requires {
    pub fn is_empty(&self) -> bool {
        self.platform.is_empty() && self.specs.is_empty()
    }

    /// Every spec must parse; a typo is an error when the project is read, not a surprise on a device.
    pub fn validate(&self) -> Result<()> {
        for (k, s) in &self.specs {
            parse_spec(s).map_err(|e| anyhow!("[tool.rii.requires] {k} = \"{s}\": {e}"))?;
        }
        Ok(())
    }

    /// The unmet needs against `facts` (`None`: the device has reported none). Empty = satisfied.
    /// A need whose fact is unknown is unmet, and says so.
    pub fn unmet(&self, facts: Option<&Facts>) -> Vec<String> {
        let none = Facts::default();
        let f = facts.unwrap_or(&none);
        let mut out = vec![];
        if !self.platform.is_empty() {
            let want = format!("platform {}", self.platform.join(" | "));
            match f.platform() {
                Fact::Has(p) if self.platform.contains(&p) => {}
                Fact::Has(p) => out.push(format!("needs {want}, has platform {p}")),
                _ => out.push(format!("needs {want}, has platform unknown")),
            }
        }
        for (k, spec) in &self.specs {
            let shown = pretty(spec);
            match f.get(k) {
                Fact::Has(v) => match satisfies(&v, spec) {
                    Ok(true) => {}
                    Ok(false) => out.push(format!("needs {} {shown}, has {} {v}", bare_name(k), bare_name(k))),
                    Err(e) => out.push(format!("needs {} {shown}, has {} {v} ({e})", bare_name(k), bare_name(k))),
                },
                Fact::Absent => out.push(format!("needs {} {shown}, has no {}", bare_name(k), bare_name(k))),
                Fact::Unknown => out.push(format!("needs {} {shown}, has {} unknown", bare_name(k), bare_name(k))),
            }
        }
        out
    }
}

fn bare_name(k: &str) -> &str {
    bare(k)
}

/// `>=12` → `>= 12`, `12` → `>= 12`, `>=2,<3` → `>= 2, < 3`.
pub fn pretty(spec: &str) -> String {
    parse_spec(spec).map(|v| v.iter().map(|(op, ver)| format!("{op} {ver}")).collect::<Vec<_>>().join(", ")).unwrap_or_else(|_| spec.to_string())
}

fn parse_spec(spec: &str) -> Result<Vec<(String, String)>> {
    let mut out = vec![];
    for part in spec.split(',').map(str::trim) {
        let (op, ver) = ["<=", ">=", "==", "<", ">", "="].iter().find_map(|op| part.strip_prefix(op).map(|r| (*op, r.trim()))).unwrap_or((">=", part));
        let op = if op == "=" { "==" } else { op };
        if parse_version(ver).is_none() {
            bail!("'{part}' is not a version spec (use e.g. \">=12\", \">=2.35, <3\")");
        }
        out.push((op.to_string(), ver.to_string()));
    }
    Ok(out)
}

fn parse_version(v: &str) -> Option<Vec<u64>> {
    if v.is_empty() {
        return None;
    }
    v.split('.').map(|p| p.parse::<u64>().ok()).collect()
}

fn compare(a: &[u64], b: &[u64]) -> std::cmp::Ordering {
    for i in 0..a.len().max(b.len()) {
        let o = a.get(i).unwrap_or(&0).cmp(b.get(i).unwrap_or(&0));
        if o != std::cmp::Ordering::Equal {
            return o;
        }
    }
    std::cmp::Ordering::Equal
}

fn satisfies(have: &str, spec: &str) -> Result<bool> {
    // A reported value like `36.4.1-tegra` is cut at the first character that is not a digit or a dot.
    let cut: String = have.chars().take_while(|c| c.is_ascii_digit() || *c == '.').collect();
    let h = parse_version(cut.trim_end_matches('.')).ok_or_else(|| anyhow!("not a version"))?;
    for (op, ver) in parse_spec(spec)? {
        let o = compare(&h, &parse_version(&ver).unwrap());
        let ok = match op.as_str() {
            ">=" => o.is_ge(),
            ">" => o.is_gt(),
            "<=" => o.is_le(),
            "<" => o.is_lt(),
            _ => o.is_eq(),
        };
        if !ok {
            return Ok(false);
        }
    }
    Ok(true)
}

/// What a release needs, resolved: `[tool.rii.requires]` as written, and for every key it leaves out,
/// what can be derived honestly from the project itself:
/// - `platform`: the platforms the project's `pixi.lock` solved the environment for (the lock cannot
///   be installed on any other);
/// - `[system-requirements]` of `pixi.toml` (the workspace-level table; feature tables are not read):
///   `cuda` → `cuda`, `libc` (glibc family, a string or `{family, version}`) → `glibc`, `macos` → `osx`,
///   `linux` → `linux`. pixi treats these as minimums the machine must offer.
///
/// Returns the needs and, per key, where each came from (for the record).
pub fn requirements(dir: &Path, explicit: &Requires, environment: Option<&str>) -> Result<(Requires, BTreeMap<String, &'static str>)> {
    let mut need = explicit.clone();
    let mut from: BTreeMap<String, &'static str> = BTreeMap::new();
    for k in explicit.specs.keys() {
        from.insert(k.clone(), "[tool.rii.requires]");
    }
    if !explicit.platform.is_empty() {
        from.insert("platform".into(), "[tool.rii.requires]");
    }
    if let Ok(text) = std::fs::read_to_string(dir.join("pixi.toml")) {
        let v: toml::Value = toml::from_str(&text)?;
        if let Some(sr) = v.get("system-requirements").and_then(|t| t.as_table()) {
            let mut put = |key: &str, ver: Option<String>| {
                if let Some(ver) = ver.filter(|s| !s.is_empty()) {
                    if !need.specs.contains_key(key) {
                        need.specs.insert(key.into(), format!(">={ver}"));
                        from.insert(key.into(), "[system-requirements]");
                    }
                }
            };
            let s = |x: &toml::Value| x.as_str().map(str::to_string);
            put("cuda", sr.get("cuda").and_then(s));
            put("osx", sr.get("macos").and_then(s));
            put("linux", sr.get("linux").and_then(s));
            if let Some(libc) = sr.get("libc") {
                match libc {
                    toml::Value::String(x) => put("glibc", Some(x.clone())),
                    toml::Value::Table(t) if t.get("family").and_then(|f| f.as_str()).is_none_or(|f| f == "glibc") => put("glibc", t.get("version").and_then(s)),
                    _ => {}
                }
            }
        }
    }
    if need.platform.is_empty() {
        if let Ok(lock) = std::fs::read_to_string(dir.join("pixi.lock")) {
            let p = lock_platforms(&lock, environment.unwrap_or("default"));
            if !p.is_empty() {
                need.platform = p;
                from.insert("platform".into(), "pixi.lock");
            }
        }
    }
    need.validate()?;
    Ok((need, from))
}

/// The platforms listed under `environments.<env>.packages` of a pixi.lock (pixi writes them as
/// two-space-indented YAML keys; `noarch` is not a platform).
pub fn lock_platforms(lock: &str, env: &str) -> Vec<String> {
    let (mut in_envs, mut in_env, mut in_pkgs) = (false, false, false);
    let mut out = vec![];
    for line in lock.lines() {
        let indent = line.len() - line.trim_start().len();
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') {
            continue;
        }
        match indent {
            0 => {
                in_envs = t == "environments:";
                in_env = false;
                in_pkgs = false;
            }
            2 if in_envs => {
                in_env = t.trim_end_matches(':') == env && t.ends_with(':');
                in_pkgs = false;
            }
            4 if in_env => in_pkgs = t == "packages:",
            6 if in_pkgs && t.ends_with(':') => {
                let p = t.trim_end_matches(':');
                if p != "noarch" {
                    out.push(p.to_string());
                }
            }
            _ => {}
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn f(platform: &str, pk: &[(&str, &str)], set: &[(&str, &str)]) -> Facts {
        Facts { platform: Some(platform.into()), packages: Some(pk.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect()), set: set.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(), source: "test".into() }
    }
    fn need(p: &[&str], s: &[(&str, &str)]) -> Requires {
        Requires { platform: p.iter().map(|x| x.to_string()).collect(), specs: s.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect() }
    }

    #[test]
    fn versions_compare_as_numbers_not_text() {
        assert!(satisfies("2.35", ">=2.35").unwrap());
        assert!(satisfies("2.100", ">=2.35").unwrap());
        assert!(!satisfies("2.9", ">=2.35").unwrap());
        assert!(satisfies("12", ">=12.0").unwrap());
        assert!(satisfies("36.4.1-tegra", ">=36").unwrap());
        assert!(satisfies("2.5", ">=2, <3").unwrap());
        assert!(!satisfies("3.0", ">=2, <3").unwrap());
        assert!(satisfies("11", "==11.0").unwrap());
        assert!(parse_spec(">=twelve").is_err());
    }

    #[test]
    fn unmet_names_the_requirement_and_what_the_device_has() {
        let n = need(&["linux-aarch64"], &[("cuda", ">=12"), ("l4t", ">=36"), ("glibc", ">=2.35")]);
        let ok = f("linux-aarch64", &[("__cuda", "12.4"), ("__glibc", "2.35")], &[("l4t", "36.4")]);
        assert!(n.unmet(Some(&ok)).is_empty());
        let old = f("linux-aarch64", &[("__cuda", "11"), ("__glibc", "2.35")], &[("l4t", "35.5")]);
        assert_eq!(n.unmet(Some(&old)), vec!["needs cuda >= 12, has cuda 11".to_string(), "needs l4t >= 36, has l4t 35.5".to_string()]);
        let mac = f("osx-arm64", &[("__osx", "15.0")], &[]);
        let u = n.unmet(Some(&mac));
        assert!(u.contains(&"needs platform linux-aarch64, has platform osx-arm64".to_string()), "{u:?}");
        assert!(u.contains(&"needs cuda >= 12, has no cuda".to_string()), "{u:?}");
        assert!(u.contains(&"needs l4t >= 36, has l4t unknown".to_string()), "{u:?}");
    }

    #[test]
    fn what_cannot_be_detected_is_unknown_and_unknown_is_unmet() {
        let n = need(&[], &[("cuda", ">=12")]);
        assert_eq!(n.unmet(None), vec!["needs cuda >= 12, has cuda unknown".to_string()]);
        let blind = Facts { platform: Some("linux-64".into()), packages: None, ..Default::default() };
        assert_eq!(n.unmet(Some(&blind)), vec!["needs cuda >= 12, has cuda unknown".to_string()]);
        assert_eq!(blind.line(), "linux-64 · glibc ? · cuda ? · osx ? · linux ?");
        // Nothing needed, nothing to check: an unknown device passes.
        assert!(need(&[], &[]).unmet(None).is_empty());
    }

    #[test]
    fn the_operator_can_set_a_fact_and_override_what_was_detected() {
        let d = f("linux-64", &[("__cuda", "12.4")], &[("__cuda", "11"), ("l4t", "36.4"), ("platform", "linux-aarch64")]);
        assert_eq!(d.get("cuda"), Fact::Has("11".into()));
        assert_eq!(d.platform(), Fact::Has("linux-aarch64".into()));
        assert_eq!(d.line(), "linux-aarch64 · cuda 11 · l4t 36.4");
        let hidden = f("linux-64", &[("__cuda", "12.4")], &[("cuda", "unknown")]);
        assert_eq!(hidden.get("cuda"), Fact::Unknown);
        let set = parse_set(&["l4t=36.4,cuda=11".into(), "platform=linux-aarch64".into()]).unwrap();
        assert_eq!(set.len(), 3);
        assert!(parse_set(&["nonsense".into()]).is_err());
    }

    #[test]
    fn pixi_info_is_read_as_pixi_names_things() {
        let j = r#"{"platform":"linux-aarch64","virtual_packages":["__unix=0=0","__linux=5.15.0=0","__glibc=2.35=0","__cuda=12.2=0","__archspec=1=aarch64"]}"#;
        let x = Facts::from_pixi_info(j, "0.84.2").unwrap();
        assert_eq!((x.get("glibc"), x.get("cuda"), x.get("osx"), x.get("l4t")), (Fact::Has("2.35".into()), Fact::Has("12.2".into()), Fact::Absent, Fact::Unknown));
    }

    #[test]
    fn requirements_are_derived_from_system_requirements_and_the_lock_and_explicit_wins() {
        let d = std::env::temp_dir().join(format!("rii-req-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("pixi.toml"), "[system-requirements]\ncuda = \"12\"\nlibc = { family = \"glibc\", version = \"2.28\" }\nmacos = \"13.0\"\n").unwrap();
        std::fs::write(d.join("pixi.lock"), "version: 6\nenvironments:\n  default:\n    channels:\n    - url: x\n    packages:\n      linux-64:\n      - conda: a\n      noarch:\n      - conda: b\n      osx-arm64:\n      - conda: c\n  other:\n    packages:\n      win-64:\n      - conda: d\npackages:\n- conda: a\n").unwrap();
        let (n, from) = requirements(&d, &need(&[], &[("cuda", ">=11")]), None).unwrap();
        assert_eq!(n.platform, vec!["linux-64", "osx-arm64"]);
        assert_eq!(n.specs["cuda"], ">=11", "explicit wins");
        assert_eq!((n.specs["glibc"].as_str(), n.specs["osx"].as_str()), (">=2.28", ">=13.0"));
        assert_eq!((from["cuda"], from["glibc"], from["platform"]), ("[tool.rii.requires]", "[system-requirements]", "pixi.lock"));
        assert!(requirements(&d, &need(&[], &[("cuda", ">=x")]), None).is_err());
        let _ = std::fs::remove_dir_all(&d);
    }
}
