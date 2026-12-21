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
                return if v == "unknown" {
                    Fact::Unknown
                } else {
                    Fact::Has(v.clone())
                };
            }
        }
        if !VIRTUAL.contains(&k) {
            return Fact::Unknown;
        }
        match &self.packages {
            None => Fact::Unknown,
            Some(p) => p
                .get(&format!("__{k}"))
                .map(|v| Fact::Has(v.clone()))
                .unwrap_or(Fact::Absent),
        }
    }

    pub fn platform(&self) -> Fact {
        match self.set.get("platform") {
            Some(v) => Fact::Has(v.clone()),
            None => self
                .platform
                .clone()
                .map(Fact::Has)
                .unwrap_or(Fact::Unknown),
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
        let list = v["virtual_packages"]
            .as_array()
            .ok_or_else(|| anyhow!("pixi info has no virtual_packages"))?;
        let mut packages = BTreeMap::new();
        for p in list.iter().filter_map(|p| p.as_str()) {
            // `name=version=build`
            let mut it = p.split('=');
            if let (Some(n), Some(ver)) = (it.next(), it.next()) {
                packages.insert(n.to_string(), ver.to_string());
            }
        }
        Ok(Facts {
            platform,
            packages: Some(packages),
            set: BTreeMap::new(),
            source: format!("pixi {pixi_version}"),
        })
    }
}

/// `a=b,c=d` pairs (the flag and the env var) into facts to set; `platform=…`, `l4t=…`, `__cuda=…`.
pub fn parse_set(items: &[String]) -> Result<BTreeMap<String, String>> {
    let mut m = BTreeMap::new();
    for it in items
        .iter()
        .flat_map(|s| s.split(','))
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        let (k, v) = it
            .split_once('=')
            .ok_or_else(|| anyhow!("fact '{it}': expected name=value"))?;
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
    /// What the project's `pixi.lock` was solved against, per platform: `linux-64` → `glibc` → `>=2.28`. Only the CLI has
    /// it, and it is not part of a record: `for_facts` puts the entries of one device's platform into `specs` (the
    /// record is flat, strings only, so that an agent of an older build reads it) before a record is written.
    #[serde(skip)]
    pub lock: BTreeMap<String, BTreeMap<String, String>>,
}

impl Requires {
    pub fn is_empty(&self) -> bool {
        self.platform.is_empty() && self.specs.is_empty() && self.lock.is_empty()
    }

    /// The needs of a device of the platform `facts` says: `specs`, and what the lock was solved against on that
    /// platform for every key `specs` does not say (what the project wrote itself wins). Flat, and without `lock`:
    /// this is what goes into a device's desired record. A device whose platform is not known gets no lock entries
    /// (its `platform` need, when there is one, holds it).
    pub fn for_facts(&self, facts: Option<&Facts>) -> Requires {
        let mut r = Requires {
            lock: BTreeMap::new(),
            ..self.clone()
        };
        if let Some(Fact::Has(p)) = facts.map(|f| f.platform()) {
            for (k, spec) in self.lock.get(&p).into_iter().flatten() {
                r.specs.entry(k.clone()).or_insert_with(|| spec.clone());
            }
        }
        r
    }

    /// The lock's needs for a line of text, equal ones together: `glibc >= 2.28 on linux-64, linux-aarch64`.
    pub fn lock_lines(&self) -> Vec<String> {
        let mut by_need: BTreeMap<(String, String), Vec<&str>> = BTreeMap::new();
        for (p, m) in &self.lock {
            for (k, spec) in m {
                by_need
                    .entry((k.clone(), spec.clone()))
                    .or_default()
                    .push(p);
            }
        }
        by_need
            .into_iter()
            .map(|((k, spec), ps)| format!("{k} {} on {}", pretty(&spec), ps.join(", ")))
            .collect()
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
        let flat = self.for_facts(facts);
        let mut out = vec![];
        if !self.platform.is_empty() {
            let want = format!("platform {}", self.platform.join(" | "));
            match f.platform() {
                Fact::Has(p) if self.platform.contains(&p) => {}
                Fact::Has(p) => out.push(format!("needs {want}, has platform {p}")),
                _ => out.push(format!("needs {want}, has platform unknown")),
            }
        }
        for (k, spec) in &flat.specs {
            let shown = pretty(spec);
            match f.get(k) {
                Fact::Has(v) => match satisfies(&v, spec) {
                    Ok(true) => {}
                    Ok(false) => out.push(format!(
                        "needs {} {shown}, has {} {v}",
                        bare_name(k),
                        bare_name(k)
                    )),
                    Err(e) => out.push(format!(
                        "needs {} {shown}, has {} {v} ({e})",
                        bare_name(k),
                        bare_name(k)
                    )),
                },
                Fact::Absent => out.push(format!(
                    "needs {} {shown}, has no {}",
                    bare_name(k),
                    bare_name(k)
                )),
                Fact::Unknown => out.push(format!(
                    "needs {} {shown}, has {} unknown",
                    bare_name(k),
                    bare_name(k)
                )),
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
    parse_spec(spec)
        .map(|v| {
            v.iter()
                .map(|(op, ver)| format!("{op} {ver}"))
                .collect::<Vec<_>>()
                .join(", ")
        })
        .unwrap_or_else(|_| spec.to_string())
}

fn parse_spec(spec: &str) -> Result<Vec<(String, String)>> {
    let mut out = vec![];
    for part in spec.split(',').map(str::trim) {
        let (op, ver) = ["<=", ">=", "==", "<", ">", "="]
            .iter()
            .find_map(|op| part.strip_prefix(op).map(|r| (*op, r.trim())))
            .unwrap_or((">=", part));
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
    let cut: String = have
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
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
/// - the virtual packages the lock was solved against, per platform (`lock_virtual_packages`: `__glibc`,
///   `__linux`, `__cuda`, `__osx` of each platform of the environment): minimums the machine must offer, kept in
///   `Requires.lock` and applied to a device by its platform (an osx device is not asked for a glibc);
/// - `[system-requirements]` of `pixi.toml` (the workspace-level table; feature tables are not read):
///   `cuda` → `cuda`, `libc` (glibc family, a string or `{family, version}`) → `glibc`, `macos` → `osx`,
///   `linux` → `linux`. pixi treats these as minimums the machine must offer. They are what the author asked
///   for, and a lock of version 7 or later already holds them (with pixi's defaults) per platform, so they are
///   read for the lock-less project and for a lock that has no virtual packages (version 6).
///
/// Returns the needs and, per key, where each came from (for the record).
pub fn requirements(
    dir: &Path,
    explicit: &Requires,
    environment: Option<&str>,
) -> Result<(Requires, BTreeMap<String, &'static str>)> {
    let mut need = explicit.clone();
    let mut from: BTreeMap<String, &'static str> = BTreeMap::new();
    for k in explicit.specs.keys() {
        from.insert(k.clone(), "[tool.rii.requires]");
    }
    if !explicit.platform.is_empty() {
        from.insert("platform".into(), "[tool.rii.requires]");
    }
    let lock = std::fs::read_to_string(dir.join("pixi.lock")).ok();
    let mut by_platform = lock
        .as_deref()
        .map(|l| lock_virtual_packages(l, environment.unwrap_or("default")))
        .unwrap_or_default();
    for m in by_platform.values_mut() {
        m.retain(|k, _| !explicit.specs.contains_key(k));
    }
    by_platform.retain(|_, m| !m.is_empty());
    need.lock = by_platform;
    if let Ok(text) = std::fs::read_to_string(dir.join("pixi.toml")) {
        let v: toml::Value = toml::from_str(&text)?;
        // The lock is the better source where it has the virtual packages: it says them per platform.
        let sr = v
            .get("system-requirements")
            .and_then(|t| t.as_table())
            .filter(|_| need.lock.is_empty());
        if let Some(sr) = sr {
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
                    toml::Value::Table(t)
                        if t.get("family")
                            .and_then(|f| f.as_str())
                            .is_none_or(|f| f == "glibc") =>
                    {
                        put("glibc", t.get("version").and_then(s))
                    }
                    _ => {}
                }
            }
        }
    }
    if need.platform.is_empty() {
        if let Some(lock) = &lock {
            let p = lock_platforms(lock, environment.unwrap_or("default"));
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

/// What the lock was solved against, per platform of environment `env`: the virtual packages that matter to the gate
/// (`__glibc`, `__linux`, `__cuda`, `__osx`), by their bare names, as the minimums a device must offer (`>=2.28`).
/// pixi (lock version 7 and later) writes them under the top-level `platforms:` list:
/// ```text
/// platforms:
/// - name: linux-64
///   virtual-packages:
///   - __unix=0
///   - __glibc=2.28
/// ```
/// A lock without that list (version 6) gives nothing, which is "not known", not "no minimum".
pub fn lock_virtual_packages(lock: &str, env: &str) -> BTreeMap<String, BTreeMap<String, String>> {
    let wanted = lock_platforms(lock, env);
    let mut out: BTreeMap<String, BTreeMap<String, String>> = BTreeMap::new();
    let (mut in_platforms, mut platform, mut in_virtual) = (false, None::<String>, false);
    for line in lock.lines() {
        let indent = line.len() - line.trim_start().len();
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') {
            continue;
        }
        if indent == 0 {
            if in_platforms && t.starts_with("- name:") {
                platform = Some(
                    t.trim_start_matches("- name:")
                        .trim()
                        .trim_matches('"')
                        .to_string(),
                );
            } else {
                in_platforms = t == "platforms:";
                platform = None;
            }
            in_virtual = false;
        } else if indent == 2 && !t.starts_with('-') {
            in_virtual = t == "virtual-packages:";
        } else if indent == 2 && in_virtual && t.starts_with("- ") {
            // `__glibc=2.28`, or `__archspec=0=x86_64`: the name, then the version.
            let mut it = t[2..].trim().split('=');
            if let (Some(n), Some(ver), Some(p)) = (it.next(), it.next(), platform.as_ref()) {
                let name = n.strip_prefix("__").unwrap_or(n);
                if VIRTUAL.contains(&name) && parse_version(ver).is_some() && wanted.contains(p) {
                    out.entry(p.clone())
                        .or_default()
                        .insert(name.to_string(), format!(">={ver}"));
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn f(platform: &str, pk: &[(&str, &str)], set: &[(&str, &str)]) -> Facts {
        Facts {
            platform: Some(platform.into()),
            packages: Some(
                pk.iter()
                    .map(|(a, b)| (a.to_string(), b.to_string()))
                    .collect(),
            ),
            set: set
                .iter()
                .map(|(a, b)| (a.to_string(), b.to_string()))
                .collect(),
            source: "test".into(),
        }
    }
    fn need(p: &[&str], s: &[(&str, &str)]) -> Requires {
        Requires {
            platform: p.iter().map(|x| x.to_string()).collect(),
            specs: s
                .iter()
                .map(|(a, b)| (a.to_string(), b.to_string()))
                .collect(),
            ..Default::default()
        }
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
        let n = need(
            &["linux-aarch64"],
            &[("cuda", ">=12"), ("l4t", ">=36"), ("glibc", ">=2.35")],
        );
        let ok = f(
            "linux-aarch64",
            &[("__cuda", "12.4"), ("__glibc", "2.35")],
            &[("l4t", "36.4")],
        );
        assert!(n.unmet(Some(&ok)).is_empty());
        let old = f(
            "linux-aarch64",
            &[("__cuda", "11"), ("__glibc", "2.35")],
            &[("l4t", "35.5")],
        );
        assert_eq!(
            n.unmet(Some(&old)),
            vec![
                "needs cuda >= 12, has cuda 11".to_string(),
                "needs l4t >= 36, has l4t 35.5".to_string()
            ]
        );
        let mac = f("osx-arm64", &[("__osx", "15.0")], &[]);
        let u = n.unmet(Some(&mac));
        assert!(
            u.contains(&"needs platform linux-aarch64, has platform osx-arm64".to_string()),
            "{u:?}"
        );
        assert!(
            u.contains(&"needs cuda >= 12, has no cuda".to_string()),
            "{u:?}"
        );
        assert!(
            u.contains(&"needs l4t >= 36, has l4t unknown".to_string()),
            "{u:?}"
        );
    }

    #[test]
    fn what_cannot_be_detected_is_unknown_and_unknown_is_unmet() {
        let n = need(&[], &[("cuda", ">=12")]);
        assert_eq!(
            n.unmet(None),
            vec!["needs cuda >= 12, has cuda unknown".to_string()]
        );
        let blind = Facts {
            platform: Some("linux-64".into()),
            packages: None,
            ..Default::default()
        };
        assert_eq!(
            n.unmet(Some(&blind)),
            vec!["needs cuda >= 12, has cuda unknown".to_string()]
        );
        assert_eq!(
            blind.line(),
            "linux-64 · glibc ? · cuda ? · osx ? · linux ?"
        );
        // Nothing needed, nothing to check: an unknown device passes.
        assert!(need(&[], &[]).unmet(None).is_empty());
    }

    #[test]
    fn the_operator_can_set_a_fact_and_override_what_was_detected() {
        let d = f(
            "linux-64",
            &[("__cuda", "12.4")],
            &[
                ("__cuda", "11"),
                ("l4t", "36.4"),
                ("platform", "linux-aarch64"),
            ],
        );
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
        assert_eq!(
            (x.get("glibc"), x.get("cuda"), x.get("osx"), x.get("l4t")),
            (
                Fact::Has("2.35".into()),
                Fact::Has("12.2".into()),
                Fact::Absent,
                Fact::Unknown
            )
        );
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
        assert_eq!(
            (n.specs["glibc"].as_str(), n.specs["osx"].as_str()),
            (">=2.28", ">=13.0")
        );
        assert_eq!(
            (from["cuda"], from["glibc"], from["platform"]),
            ("[tool.rii.requires]", "[system-requirements]", "pixi.lock")
        );
        assert!(requirements(&d, &need(&[], &[("cuda", ">=x")]), None).is_err());
        let _ = std::fs::remove_dir_all(&d);
    }

    /// A version 7 lock of one environment solved for two platforms, with pixi's own defaults as virtual packages (what
    /// `pixi lock` writes when the manifest has no `[system-requirements]`), and a second environment on a third.
    const LOCK7: &str = "version: 7\nplatforms:\n- name: linux-64\n  virtual-packages:\n  - __unix=0\n  - __linux=4.18\n  - __glibc=2.28\n  - __archspec=0=x86_64\n- name: osx-arm64\n  virtual-packages:\n  - __unix=0\n  - __osx=13.0\n  - __archspec=0=m1\n- name: win-64\n  virtual-packages:\n  - __win=0\nenvironments:\n  default:\n    channels:\n    - url: x\n    packages:\n      linux-64:\n      - conda: a\n      osx-arm64:\n      - conda: c\n  other:\n    packages:\n      win-64:\n      - conda: d\npackages:\n- conda: a\n";

    fn project_with(tag: &str, toml: &str, lock: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!("rii-req-{tag}-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("pixi.toml"), toml).unwrap();
        std::fs::write(d.join("pixi.lock"), lock).unwrap();
        d
    }

    #[test]
    fn a_lock_that_was_solved_against_a_glibc_holds_a_device_below_it_though_the_manifest_says_nothing(
    ) {
        // No `[system-requirements]`: before, the lock's own virtual packages were not read, and a device with a glibc
        // older than the one the packages were solved against passed the gate and failed on the device.
        let d = project_with("lock-only", "[workspace]\nname = \"x\"\n", LOCK7);
        let (n, _) = requirements(&d, &need(&[], &[]), None).unwrap();
        let old = f("linux-64", &[("__glibc", "2.17"), ("__linux", "5.10")], &[]);
        assert_eq!(
            n.unmet(Some(&old)),
            vec!["needs glibc >= 2.28, has glibc 2.17".to_string()]
        );
        let old_kernel = f("linux-64", &[("__glibc", "2.35"), ("__linux", "3.10")], &[]);
        assert_eq!(
            n.unmet(Some(&old_kernel)),
            vec!["needs linux >= 4.18, has linux 3.10".to_string()]
        );
        let fine = f("linux-64", &[("__glibc", "2.28"), ("__linux", "4.18")], &[]);
        assert!(n.unmet(Some(&fine)).is_empty(), "the minimum itself passes");
        // A device whose glibc cannot be read is unmet like any unknown fact.
        let blind = Facts {
            platform: Some("linux-64".into()),
            packages: None,
            ..Default::default()
        };
        assert!(
            n.unmet(Some(&blind)).iter().all(|u| u.contains("unknown"))
                && n.unmet(Some(&blind)).len() == 2,
            "{:?}",
            n.unmet(Some(&blind))
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn the_lock_says_its_needs_per_platform_and_a_device_is_asked_only_for_its_own() {
        assert_eq!(
            lock_platforms(LOCK7, "default"),
            vec!["linux-64", "osx-arm64"]
        );
        let by = lock_virtual_packages(LOCK7, "default");
        assert_eq!(
            by.keys().collect::<Vec<_>>(),
            vec!["linux-64", "osx-arm64"],
            "win-64 belongs to the other environment; {by:?}"
        );
        assert_eq!(
            by["linux-64"],
            [("glibc", ">=2.28"), ("linux", ">=4.18")]
                .iter()
                .map(|(a, b)| (a.to_string(), b.to_string()))
                .collect(),
            "__unix and __archspec are not needs"
        );
        assert_eq!(
            by["osx-arm64"],
            [("osx", ">=13.0")]
                .iter()
                .map(|(a, b)| (a.to_string(), b.to_string()))
                .collect()
        );
        assert_eq!(
            lock_virtual_packages(LOCK7, "other")
                .keys()
                .collect::<Vec<_>>(),
            Vec::<&String>::new(),
            "win-64 has none of the four"
        );
        // A lock of version 6 has no such list: nothing is known, nothing is asked.
        assert!(lock_virtual_packages("version: 6\nenvironments:\n  default:\n    packages:\n      linux-64:\n      - conda: a\n", "default").is_empty());

        let d = project_with("per-platform", "[workspace]\nname = \"x\"\n", LOCK7);
        let (n, _) = requirements(&d, &need(&[], &[]), None).unwrap();
        assert!(
            n.specs.is_empty() && !n.is_empty(),
            "the lock's needs are not flat specs: {n:?}"
        );
        assert_eq!(
            n.lock_lines(),
            vec![
                "glibc >= 2.28 on linux-64".to_string(),
                "linux >= 4.18 on linux-64".to_string(),
                "osx >= 13.0 on osx-arm64".to_string()
            ]
        );
        // A linux device is asked for glibc and the kernel, not for macOS; a mac for macOS, not for glibc.
        let linux = f("linux-64", &[("__glibc", "2.35"), ("__linux", "6.1")], &[]);
        let mac = f("osx-arm64", &[("__osx", "12.0")], &[]);
        let other = f("osx-arm64", &[("__osx", "14.0")], &[]);
        assert!(n.unmet(Some(&linux)).is_empty());
        assert_eq!(
            n.unmet(Some(&mac)),
            vec!["needs osx >= 13.0, has osx 12.0".to_string()]
        );
        assert!(n.unmet(Some(&other)).is_empty());
        // What goes into a device's record is flat (an agent of an older build reads strings and nothing else) and carries
        // the needs of that device's platform only.
        let rec = n.for_facts(Some(&mac));
        assert!(
            rec.lock.is_empty() && rec.specs.len() == 1 && rec.specs["osx"] == ">=13.0",
            "{rec:?}"
        );
        let json = serde_json::to_value(n.for_facts(Some(&linux))).unwrap();
        assert_eq!(
            json,
            serde_json::json!({"platform": ["linux-64", "osx-arm64"], "glibc": ">=2.28", "linux": ">=4.18"})
        );
        assert_eq!(
            serde_json::to_value(&n).unwrap(),
            serde_json::json!({"platform": ["linux-64", "osx-arm64"]}),
            "the lock's table is not a record field"
        );
        assert!(
            n.for_facts(None).specs.is_empty(),
            "a device whose platform is not known gets none; its platform need holds it"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn what_the_manifest_says_wins_over_the_lock_and_system_requirements_are_read_only_without_it()
    {
        // The author's `[tool.rii.requires]` glibc wins over the lock's, per key.
        let d = project_with("explicit", "[workspace]\nname = \"x\"\n", LOCK7);
        let (n, _) = requirements(&d, &need(&[], &[("glibc", ">=2.35")]), None).unwrap();
        let linux = f("linux-64", &[("__glibc", "2.31"), ("__linux", "6.1")], &[]);
        assert_eq!(
            n.unmet(Some(&linux)),
            vec!["needs glibc >= 2.35, has glibc 2.31".to_string()]
        );
        assert_eq!(
            n.lock["linux-64"].keys().collect::<Vec<_>>(),
            vec!["linux"],
            "the key the manifest set is not asked twice"
        );
        let _ = std::fs::remove_dir_all(&d);
        // With a lock that holds the virtual packages, `[system-requirements]` is not read on top: a flat `macos` need
        // would hold every linux device of a project that also builds for macs. A lock without them still uses it.
        let d = project_with("sysreq", "[system-requirements]\nmacos = \"13.0\"\n", LOCK7);
        let (n, _) = requirements(&d, &need(&[], &[]), None).unwrap();
        assert!(n.specs.is_empty(), "{n:?}");
        assert!(n
            .unmet(Some(&f(
                "linux-64",
                &[("__glibc", "2.35"), ("__linux", "6.1")],
                &[]
            )))
            .is_empty());
        let _ = std::fs::remove_dir_all(&d);
        let v6 = "version: 6\nenvironments:\n  default:\n    packages:\n      linux-64:\n      - conda: a\n";
        let d = project_with("v6", "[system-requirements]\nlibc = \"2.31\"\n", v6);
        let (n, from) = requirements(&d, &need(&[], &[]), None).unwrap();
        assert_eq!(
            (n.specs["glibc"].as_str(), from["glibc"]),
            (">=2.31", "[system-requirements]")
        );
        let _ = std::fs::remove_dir_all(&d);
    }
}
