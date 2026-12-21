//! A detector model as the fleet ships it: an ONNX file and a manifest, `model.toml`, schema [`SCHEMA`].
//! No package manager is involved: the drone fetches the manifest and the files it names, checks every hash, checks
//! that its own payload can run the network, and only then puts the model beside the one it has.
//!
//! The chain of trust is: the operator's signed desired record carries the whole SHA-256 of the manifest (`Desired.model_sha256`);
//! the manifest carries the whole SHA-256 of the network and of the golden frames; the network file carries its opset, which the
//! manifest names too and which is checked against the file. Docs: docs/detector.md, "A model is a file and a manifest".

use anyhow::{anyhow, bail, ensure, Context, Result};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;

use crate::sha256_hex;

/// The `schema` a model manifest carries. A manifest of any other schema is refused, so that a stray file, or one written for
/// another reader, is never taken for a model. `robolab` is the project's old working name, kept in the file format on purpose.
/// The twin and the brain read `[day]` and `[evening]` of the same file (`twin::detector`).
pub const SCHEMA: &str = "robolab.detector.v2";

/// The name of the folder (next to the model's id, in `models/`) that holds the manifest and the files of an installed model.
pub const MODEL_DIR_SUFFIX: &str = ".d";

/// The detector rates of one light: what the twin and the emulated detector of the brain draw from.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct Rates {
    pub p_detect: f64,
    pub false_per_km: f64,
}

/// `[onnx]`: the network file, and the golden frames it is checked against. Both are named by their whole SHA-256.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct Onnx {
    pub file: String,
    pub sha256: String,
    /// The score above which a box counts as a detection.
    pub threshold: f64,
    /// Free text: what the outputs are.
    #[serde(default)]
    pub outputs: Option<String>,
    /// Golden frames with the outputs a correct runtime gives (an `.npz`). Shipped with the model when named.
    #[serde(default)]
    pub golden: Option<String>,
    #[serde(default)]
    pub golden_sha256: Option<String>,
    #[serde(default)]
    pub trained_on: Vec<String>,
}

/// The input tensor of the network.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct Input {
    pub name: String,
    pub dtype: String,
    pub shape: Vec<u64>,
    /// `NHWC`, `NCHW`, ...
    pub layout: String,
    /// The order of the colour channels, when the tensor is an image (`RGB`).
    #[serde(default)]
    pub channels: Option<String>,
}

/// `[compat]`: what a drone must have to run the network.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct Compat {
    /// The runtime, by the name its payload reports among its library versions (`onnxruntime`).
    pub runtime: String,
    /// The first version of that runtime that loads the file. Declared by whoever releases the model; the opset below is checked
    /// against the file itself, this one against what the drone reports.
    pub min_version: String,
    /// The ONNX opset of the default domain, which the file itself must say too.
    pub opset: u64,
    pub input: Input,
}

/// `[provenance]`: where the network came from.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct Provenance {
    pub trained_with: String,
    /// The training data, in words.
    pub data: String,
    /// The SHA-256 of the data's index file, where one exists.
    #[serde(default)]
    pub data_sha256: Option<String>,
    pub trained_at: String,
    pub trained_by: String,
}

#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct Manifest {
    pub schema: String,
    pub name: String,
    pub day: Rates,
    pub evening: Rates,
    pub onnx: Onnx,
    pub compat: Compat,
    pub provenance: Provenance,
}

/// One file that is part of a model.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelFile {
    pub name: String,
    pub sha256: String,
}

impl ModelFile {
    /// The id this file has in a hub's cache and on a drone's disk: the first 16 characters of its hash, a dash and its name,
    /// as every model artifact is named.
    pub fn id(&self) -> String {
        format!("{}-{}", &self.sha256[..16], self.name)
    }
}

/// A name that is one path component and nothing that is hidden: safe to put under a folder of ours.
pub fn plain_file_name(n: &str) -> bool {
    !n.is_empty()
        && n.len() <= 128
        && !n.contains(['/', '\\', '\0'])
        && !n.starts_with('.')
        && n.chars().all(|c| !c.is_control())
}

fn is_sha256(s: &str) -> bool {
    s.len() == 64 && s.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
}

/// The leading numbers of a version (`1.11.1` → [1, 11, 1], `1.32.0rc1` → [1, 32, 0]); None when it does not start with one.
pub fn parse_version(v: &str) -> Option<Vec<u64>> {
    let mut out = vec![];
    for part in v.trim().split('.') {
        let digits: String = part.chars().take_while(|c| c.is_ascii_digit()).collect();
        if digits.is_empty() {
            break;
        }
        out.push(digits.parse().ok()?);
        if digits.len() != part.len() {
            break; // `0rc1`: the number stops the version
        }
    }
    (!out.is_empty()).then_some(out)
}

/// `a >= b` for two versions of any length (`1.13` and `1.13.0` are equal).
fn at_least(a: &[u64], b: &[u64]) -> bool {
    let n = a.len().max(b.len());
    (0..n)
        .map(|i| {
            (
                a.get(i).copied().unwrap_or(0),
                b.get(i).copied().unwrap_or(0),
            )
        })
        .find(|(x, y)| x != y)
        .is_none_or(|(x, y)| x > y)
}

/// What the agent found out about a drone and a model.
#[derive(Debug, PartialEq)]
pub enum Fit {
    /// The payload reports the runtime and its version satisfies the manifest.
    Runs { runtime: String, found: String },
    /// The payload is a brain: it flies the model from its rates (`[day]`, `[evening]`) and never runs the network.
    Emulated,
}

impl Manifest {
    /// Reads a manifest and refuses it unless every field is in order. A schema that is not [`SCHEMA`] is refused first, so a
    /// manifest of a later schema says that, and not which of its fields this reader does not know.
    pub fn parse(bytes: &[u8]) -> Result<Manifest> {
        let text = std::str::from_utf8(bytes).context("the manifest is not valid text")?;
        let raw: toml::Value = toml::from_str(text).context("the manifest is not valid TOML")?;
        let schema = raw.get("schema").and_then(|s| s.as_str()).unwrap_or("");
        ensure!(
            schema == SCHEMA,
            "the manifest's schema is '{schema}'; this build reads '{SCHEMA}' only"
        );
        let m: Manifest = raw
            .try_into()
            .context("the manifest is not a model manifest")?;
        m.validate()?;
        Ok(m)
    }

    fn validate(&self) -> Result<()> {
        ensure!(
            plain_file_name(&self.name)
                && self
                    .name
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || "._-".contains(c)),
            "the model's name '{}' is not a plain name (letters, digits, . _ -)",
            self.name
        );
        for (light, r) in [("day", self.day), ("evening", self.evening)] {
            ensure!(
                (0.0..=1.0).contains(&r.p_detect)
                    && r.false_per_km >= 0.0
                    && r.false_per_km.is_finite(),
                "[{light}]: p_detect must be 0..1 and false_per_km >= 0"
            );
        }
        let o = &self.onnx;
        ensure!(
            plain_file_name(&o.file),
            "[onnx] file '{}' is not a plain file name",
            o.file
        );
        ensure!(
            is_sha256(&o.sha256),
            "[onnx] sha256 is not a whole lowercase SHA-256"
        );
        ensure!(
            o.threshold > 0.0 && o.threshold <= 1.0,
            "[onnx] threshold must be in (0, 1]"
        );
        match (&o.golden, &o.golden_sha256) {
            (None, None) => {}
            (Some(g), Some(h)) => {
                ensure!(
                    plain_file_name(g) && *g != o.file,
                    "[onnx] golden '{g}' is not a plain file name of its own"
                );
                ensure!(
                    is_sha256(h),
                    "[onnx] golden_sha256 is not a whole lowercase SHA-256"
                );
            }
            _ => bail!("[onnx] golden and golden_sha256 go together"),
        }
        let c = &self.compat;
        ensure!(
            !c.runtime.is_empty()
                && c.runtime
                    .chars()
                    .all(|ch| ch.is_ascii_alphanumeric() || "_-".contains(ch)),
            "[compat] runtime '{}' is not a name",
            c.runtime
        );
        ensure!(
            parse_version(&c.min_version).is_some(),
            "[compat] min_version '{}' is not a version",
            c.min_version
        );
        ensure!(c.opset > 0, "[compat] opset must be a positive number");
        ensure!(
            !c.input.name.is_empty()
                && !c.input.dtype.is_empty()
                && !c.input.layout.is_empty()
                && !c.input.shape.is_empty()
                && c.input.shape.iter().all(|d| *d > 0),
            "[compat.input] needs a name, a dtype, a layout and a shape of positive sizes"
        );
        if let Some(h) = &self.provenance.data_sha256 {
            ensure!(
                is_sha256(h),
                "[provenance] data_sha256 is not a whole lowercase SHA-256"
            );
        }
        ensure!(
            !self.provenance.trained_with.is_empty()
                && !self.provenance.trained_at.is_empty()
                && !self.provenance.trained_by.is_empty()
                && !self.provenance.data.is_empty(),
            "[provenance] says what trained the model, on which data, when and by whom"
        );
        Ok(())
    }

    /// The name this model's manifest has on the wire and in an id: `<name>.toml`. It does not depend on what the file is
    /// called on the operator's disk, so an id and the model it names cannot come apart.
    pub fn wire_name(&self) -> String {
        format!("{}.toml", self.name)
    }

    /// The files that ship with the manifest: the network, and the golden frames when they are named.
    pub fn files(&self) -> Vec<ModelFile> {
        let mut v = vec![ModelFile {
            name: self.onnx.file.clone(),
            sha256: self.onnx.sha256.clone(),
        }];
        if let (Some(g), Some(h)) = (&self.onnx.golden, &self.onnx.golden_sha256) {
            v.push(ModelFile {
                name: g.clone(),
                sha256: h.clone(),
            });
        }
        v
    }

    /// The ONNX file's own opset against the manifest's. A manifest that names another opset than its file is refused: the
    /// compatibility check would be made on a number nobody had looked at.
    pub fn check_network(&self, onnx_bytes: &[u8]) -> Result<()> {
        let got = onnx_opset(onnx_bytes).ok_or_else(|| {
            anyhow!(
                "{} is not an ONNX file the agent can read the opset of",
                self.onnx.file
            )
        })?;
        ensure!(
            got == self.compat.opset,
            "REFUSED: the manifest says {} is written in ONNX opset {}, the file says opset {got}",
            self.onnx.file,
            self.compat.opset
        );
        Ok(())
    }

    /// Whether the drone can fly this model, from what its payload reports of itself (`DeviceState.libs`: the versions the
    /// payload's latest health report names). Fails closed: a payload that reports no version of the runtime is refused, the
    /// same as one whose version is too old. The refusal says the model, the runtime, the version found, the version needed and
    /// the opset, in plain words.
    ///
    /// The one exception is a brain (it reports its own `brain` version and no runtime): it draws its detections from the
    /// manifest's rates and never loads the network, so there is nothing for a runtime to refuse.
    pub fn fits(&self, libs: &BTreeMap<String, String>) -> Result<Fit, String> {
        let c = &self.compat;
        let need = format!(
            "{} >= {} (ONNX opset {})",
            c.runtime, c.min_version, c.opset
        );
        let Some(found) = libs.get(&c.runtime) else {
            if libs.contains_key("brain") {
                return Ok(Fit::Emulated);
            }
            let says = if libs.is_empty() {
                "reports no library versions at all (no payload, or one that does not report them yet)".to_string()
            } else {
                format!(
                    "reports no {} (it reports {})",
                    c.runtime,
                    libs.iter()
                        .map(|(k, v)| format!("{k} {v}"))
                        .collect::<Vec<_>>()
                        .join(", ")
                )
            };
            return Err(format!("REFUSED (compatibility): model {} needs {need}; this drone's payload {says}; with no version to check it is refused, not guessed", self.name));
        };
        let (have, want) = (parse_version(found), parse_version(&c.min_version));
        match (have, want) {
            (Some(h), Some(w)) if at_least(&h, &w) => Ok(Fit::Runs { runtime: c.runtime.clone(), found: found.clone() }),
            (Some(_), _) => Err(format!("REFUSED (compatibility): model {} is written in ONNX opset {} and needs {} >= {}; this drone's perception reports {} {found}", self.name, c.opset, c.runtime, c.min_version, c.runtime)),
            (None, _) => Err(format!("REFUSED (compatibility): model {} needs {need}; this drone's payload reports {} '{found}', which is not a version", self.name, c.runtime)),
        }
    }
}

/// The highest opset of the default domain that an ONNX file names (`opset_import` of its `ModelProto`), read from the file's
/// own top level without loading the graph. None when the bytes are not a `ModelProto` or name no default-domain opset.
pub fn onnx_opset(bytes: &[u8]) -> Option<u64> {
    fn varint(b: &[u8], at: &mut usize) -> Option<u64> {
        let (mut v, mut shift) = (0u64, 0);
        loop {
            let byte = *b.get(*at)?;
            *at += 1;
            v |= u64::from(byte & 0x7f).checked_shl(shift)?;
            if byte & 0x80 == 0 {
                return Some(v);
            }
            shift += 7;
            if shift > 63 {
                return None;
            }
        }
    }
    /// One field of the message: (number, wire type, the bytes of a length-delimited one, the value of a varint).
    type Field<'a> = (u64, u64, &'a [u8], u64);
    // Every field of the message.
    fn fields(b: &[u8]) -> Option<Vec<Field<'_>>> {
        let (mut at, mut out) = (0, vec![]);
        while at < b.len() {
            let key = varint(b, &mut at)?;
            let (num, wire) = (key >> 3, key & 7);
            match wire {
                0 => out.push((num, wire, &b[0..0], varint(b, &mut at)?)),
                1 => at = at.checked_add(8).filter(|e| *e <= b.len())?,
                2 => {
                    let len = usize::try_from(varint(b, &mut at)?).ok()?;
                    let end = at.checked_add(len).filter(|e| *e <= b.len())?;
                    out.push((num, wire, &b[at..end], 0));
                    at = end;
                }
                5 => at = at.checked_add(4).filter(|e| *e <= b.len())?,
                _ => return None,
            }
        }
        Some(out)
    }
    let top = fields(bytes)?;
    // ir_version (field 1) is a varint and the graph (field 7) is there in every model: what is not one is not a ModelProto.
    top.iter().find(|f| f.0 == 1 && f.1 == 0)?;
    top.iter().find(|f| f.0 == 7 && f.1 == 2)?;
    top.iter()
        .filter(|f| f.0 == 8 && f.1 == 2)
        .filter_map(|f| {
            let inner = fields(f.2)?;
            let domain = inner
                .iter()
                .find(|x| x.0 == 1 && x.1 == 2)
                .map(|x| x.2)
                .unwrap_or(b"");
            let version = inner.iter().find(|x| x.0 == 2 && x.1 == 0).map(|x| x.3)?;
            (domain.is_empty() || domain == b"ai.onnx").then_some(version)
        })
        .max()
}

/// A model as the operator holds it: the manifest bytes as they are (their hash is the model's), the parsed manifest, and the
/// files the manifest names, each checked against its hash.
#[derive(Clone, Debug)]
pub struct Bundle {
    pub manifest_bytes: Vec<u8>,
    pub manifest: Manifest,
    /// The files, in the order of [`Manifest::files`], with their bytes.
    pub files: Vec<(ModelFile, Vec<u8>)>,
}

impl Bundle {
    /// Reads the manifest at `path` and the files it names from the same folder. Refuses a file whose hash is not the one the
    /// manifest names: the operator's own mistake is caught on the operator's side, before anything is sent.
    pub fn load(path: &Path) -> Result<Bundle> {
        let manifest_bytes = std::fs::read(path)
            .with_context(|| format!("cannot read the model manifest {}", path.display()))?;
        let dir = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or(Path::new("."));
        let manifest = Manifest::parse(&manifest_bytes)
            .with_context(|| format!("{} is not a model manifest", path.display()))?;
        let mut files = vec![];
        for f in manifest.files() {
            let p = dir.join(&f.name);
            let bytes = std::fs::read(&p).with_context(|| {
                format!(
                    "cannot read {}, which the manifest {} names",
                    p.display(),
                    path.display()
                )
            })?;
            files.push((f, bytes));
        }
        Bundle::from_parts(manifest_bytes, files)
    }

    /// Checks a manifest and the files that go with it, whoever read them: every file against its hash, the network against the
    /// opset the manifest names.
    pub fn from_parts(manifest_bytes: Vec<u8>, files: Vec<(ModelFile, Vec<u8>)>) -> Result<Bundle> {
        let manifest = Manifest::parse(&manifest_bytes)?;
        ensure!(
            files.iter().map(|(f, _)| f.clone()).collect::<Vec<_>>() == manifest.files(),
            "the files are not the ones the manifest names"
        );
        for (f, bytes) in &files {
            let got = sha256_hex(bytes);
            ensure!(
                got == f.sha256,
                "{} has SHA-256 {got}, the manifest names {}",
                f.name,
                f.sha256
            );
        }
        manifest.check_network(&files[0].1)?;
        Ok(Bundle {
            manifest_bytes,
            manifest,
            files,
        })
    }

    /// The model's id: the first 16 characters of the manifest's hash, a dash and `<name>.toml`.
    pub fn id(&self) -> String {
        format!(
            "{}-{}",
            &sha256_hex(&self.manifest_bytes)[..16],
            self.manifest.wire_name()
        )
    }

    /// Every artifact of the model as (id, bytes): the manifest first, then its files.
    pub fn artifacts(&self) -> Vec<(String, &[u8])> {
        let mut v: Vec<(String, &[u8])> = vec![(self.id(), &self.manifest_bytes)];
        v.extend(self.files.iter().map(|(f, b)| (f.id(), b.as_slice())));
        v
    }
}

/// Small models for the tests of this crate, of the agent and of the CLI (the way `rii_tls::testing` makes certificates). The
/// network is a few bytes that are a valid `ModelProto` as far as its opset goes; the agent never loads it.
pub mod testing {
    use super::*;

    /// A tiny ModelProto: ir_version 8, a graph of one byte (`tag`), opset_import { domain "", version `opset` }.
    pub fn tiny_onnx(opset: u64, tag: u8) -> Vec<u8> {
        vec![0x08, 0x08, 0x3a, 0x01, tag, 0x42, 0x02, 0x10, opset as u8]
    }

    /// The text of a manifest for the model `name` whose network is `onnx`. `extra` is put among the top-level keys.
    pub fn manifest_text(name: &str, onnx: &[u8], opset: u64, min: &str, extra: &str) -> String {
        format!(
            "schema = \"{SCHEMA}\"\nname = \"{name}\"\n{extra}\n[day]\np_detect = 0.9\nfalse_per_km = 0.1\n[evening]\np_detect = 0.5\nfalse_per_km = 2.0\n\
             [onnx]\nfile = \"{name}.onnx\"\nsha256 = \"{}\"\nthreshold = 0.5\n\
             [compat]\nruntime = \"onnxruntime\"\nmin_version = \"{min}\"\nopset = {opset}\n\
             [compat.input]\nname = \"image\"\ndtype = \"uint8\"\nshape = [1, 4, 4, 3]\nlayout = \"NHWC\"\n\
             [provenance]\ntrained_with = \"a test\"\ndata = \"none\"\ntrained_at = \"2026-12-20\"\ntrained_by = \"a test\"\n",
            sha256_hex(onnx)
        )
    }

    /// A model of opset 17 that needs onnxruntime 1.13, whose network differs with `tag`.
    pub fn bundle(name: &str, tag: u8) -> Bundle {
        bundle_with(name, tag, "")
    }

    /// The same, with `extra` among the manifest's top-level keys (a stand-in payload reads its numbers there).
    pub fn bundle_with(name: &str, tag: u8, extra: &str) -> Bundle {
        let onnx = tiny_onnx(17, tag);
        let text = manifest_text(name, &onnx, 17, "1.13", extra).into_bytes();
        let f = Manifest::parse(&text)
            .expect("a manifest of the tests")
            .files()
            .remove(0);
        Bundle::from_parts(text, vec![(f, onnx)]).expect("a bundle of the tests")
    }
}

#[cfg(test)]
mod tests {
    use super::testing::*;
    use super::*;

    fn libs(pairs: &[(&str, &str)]) -> BTreeMap<String, String> {
        pairs
            .iter()
            .map(|(k, v)| (k.to_string(), v.to_string()))
            .collect()
    }

    #[test]
    fn a_manifest_parses_and_an_unknown_schema_or_a_bad_field_does_not() {
        let onnx = tiny_onnx(17, 1);
        let ok = manifest_text("m", &onnx, 17, "1.13", "");
        let m = Manifest::parse(ok.as_bytes()).unwrap();
        assert_eq!(
            (m.name.as_str(), m.compat.opset, m.files().len()),
            ("m", 17, 1)
        );
        assert_eq!(m.wire_name(), "m.toml");
        let e = Manifest::parse(ok.replace("detector.v2", "detector.v3").as_bytes()).unwrap_err();
        assert!(
            format!("{e}").contains("schema is 'robolab.detector.v3'"),
            "{e}"
        );
        assert!(
            Manifest::parse(ok.replace("detector.v2", "detector.v1").as_bytes()).is_err(),
            "the old schema has no network, no compat, no provenance"
        );
        for (what, bad) in [
            ("a short hash", ok.replace(&sha256_hex(&onnx), "abc")),
            (
                "an upper-case hash",
                ok.replace(&sha256_hex(&onnx), &sha256_hex(&onnx).to_uppercase()),
            ),
            (
                "a path as the file name",
                ok.replace("file = \"m.onnx\"", "file = \"../m.onnx\""),
            ),
            ("no compat", ok.replace("[compat]", "[compatible]")),
            (
                "a version that is not one",
                ok.replace("min_version = \"1.13\"", "min_version = \"new\""),
            ),
            (
                "a golden file with no hash",
                ok.replace("threshold = 0.5\n", "threshold = 0.5\ngolden = \"g.npz\"\n"),
            ),
            (
                "a rate out of range",
                ok.replace("p_detect = 0.9", "p_detect = 1.9"),
            ),
            (
                "a name with a slash",
                ok.replace("name = \"m\"", "name = \"a/b\""),
            ),
        ] {
            assert!(
                Manifest::parse(bad.as_bytes()).is_err(),
                "{what} must be refused"
            );
        }
    }

    #[test]
    fn versions_compare_as_numbers() {
        assert_eq!(parse_version("1.11.1"), Some(vec![1, 11, 1]));
        assert_eq!(parse_version("1.32.0rc1"), Some(vec![1, 32, 0]));
        assert_eq!(parse_version("dev"), None);
        let ge =
            |a: &str, b: &str| at_least(&parse_version(a).unwrap(), &parse_version(b).unwrap());
        assert!(
            ge("1.32.0", "1.13")
                && ge("1.13", "1.13.0")
                && ge("1.13.0", "1.13")
                && ge("2.0", "1.99.9")
        );
        assert!(
            !ge("1.11.1", "1.13") && !ge("1.9", "1.13"),
            "1.9 is older than 1.13 although '9' > '13' as text"
        );
    }

    #[test]
    fn the_drone_is_asked_what_it_runs_and_a_missing_answer_is_a_refusal() {
        let m = Manifest::parse(manifest_text("m", &tiny_onnx(17, 1), 17, "1.13", "").as_bytes())
            .unwrap();
        assert_eq!(
            m.fits(&libs(&[("onnxruntime", "1.32.0"), ("python", "3.13.1")])),
            Ok(Fit::Runs {
                runtime: "onnxruntime".into(),
                found: "1.32.0".into()
            })
        );
        let old = m
            .fits(&libs(&[
                ("onnxruntime", "1.11.1"),
                ("python", "3.10.14"),
                ("numpy", "1.26.4"),
            ]))
            .unwrap_err();
        for part in [
            "onnxruntime >= 1.13",
            "opset 17",
            "reports onnxruntime 1.11.1",
            "model m",
        ] {
            assert!(old.contains(part), "{part} must be in the refusal: {old}");
        }
        let none = m.fits(&libs(&[])).unwrap_err();
        assert!(
            none.contains("no library versions") && none.contains("REFUSED"),
            "{none}"
        );
        let no_ort = m
            .fits(&libs(&[("python", "3.13.1"), ("numpy", "2.1.0")]))
            .unwrap_err();
        assert!(
            no_ort.contains("reports no onnxruntime") && no_ort.contains("numpy 2.1.0"),
            "{no_ort}"
        );
        assert!(m
            .fits(&libs(&[("onnxruntime", "latest")]))
            .unwrap_err()
            .contains("not a version"));
        // A brain flies the rates and never loads the network.
        assert_eq!(
            m.fits(&libs(&[("brain", "0.1.0"), ("backend", "kinematic")])),
            Ok(Fit::Emulated)
        );
        // ...unless it says it also has the runtime: then the version counts.
        assert!(m
            .fits(&libs(&[("brain", "0.1.0"), ("onnxruntime", "1.11.1")]))
            .is_err());
    }

    #[test]
    fn the_opset_is_read_from_the_file_itself() {
        assert_eq!(onnx_opset(&tiny_onnx(17, 1)), Some(17));
        assert_eq!(onnx_opset(&tiny_onnx(9, 1)), Some(9));
        assert_eq!(onnx_opset(b"not an onnx file at all"), None);
        assert_eq!(onnx_opset(&[]), None);
        let mut cut = tiny_onnx(17, 1);
        cut.pop();
        assert_eq!(onnx_opset(&cut), None, "a file cut short is not read");
        let m = Manifest::parse(manifest_text("m", &tiny_onnx(17, 1), 16, "1.13", "").as_bytes())
            .unwrap();
        let e = m.check_network(&tiny_onnx(17, 1)).unwrap_err();
        assert!(
            format!("{e}").contains("opset 16") && format!("{e}").contains("opset 17"),
            "{e}"
        );
    }

    /// The real network of the repository is opset 17: the manifest of boat-good says so, and says it truthfully.
    #[test]
    fn the_real_models_of_the_repository_are_what_their_manifests_say() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../payloads/models");
        for name in ["boat-good", "boat-evening-blind"] {
            let b = Bundle::load(&dir.join(format!("{name}.toml")))
                .unwrap_or_else(|e| panic!("{name}: {e:#}"));
            assert_eq!(b.manifest.name, name);
            assert_eq!(onnx_opset(&b.files[0].1), Some(17), "{name}");
            assert_eq!(
                b.manifest.files().len(),
                2,
                "the golden frames ship with the model"
            );
            assert!(b.id().ends_with(&format!("-{name}.toml")));
        }
    }

    #[test]
    fn a_bundle_refuses_a_file_that_is_not_the_one_the_manifest_names() {
        let onnx = tiny_onnx(17, 1);
        let text = manifest_text("m", &onnx, 17, "1.13", "").into_bytes();
        let m = Manifest::parse(&text).unwrap();
        let ok =
            Bundle::from_parts(text.clone(), vec![(m.files()[0].clone(), onnx.clone())]).unwrap();
        assert_eq!(ok.artifacts().len(), 2);
        assert!(ok.id().starts_with(&sha256_hex(&text)[..16]));
        let swapped = tiny_onnx(17, 2);
        let e = Bundle::from_parts(text, vec![(m.files()[0].clone(), swapped)]).unwrap_err();
        assert!(format!("{e}").contains("the manifest names"), "{e}");
    }
}
