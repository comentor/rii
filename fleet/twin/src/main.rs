use patrol_core::Logic;
use std::io::{BufWriter, IsTerminal, Write};
use std::path::PathBuf;
use std::time::Instant;
use twin::{load_site, report, run, Config, Detector, Light};

const HELP: &str = "\
twin — the fast twin of the patrol

  twin [options]

  --site DIR        folder with site.json and the rasters        [patrol/DEFAULT_SITE: patrol/site-bc]
  --fleet LIST      logic of each drone: v1, v2 or v3            [v2,v2,v2,v2]
  --minutes N       simulated minutes                            [30]
  --wind X,Y        mean wind, m/s: where the air moves (x east) [0,0]
  --gust S          gust strength, m/s                           [0]
  --seed N          seed of gusts, delays, losses and boats      [1]
  --delay A,B       message delay between A and B seconds        [0.02,0.10]
  --loss P          share of messages lost, 0..1                 [0]
  --kill ID@T       silence drone ID at second T
  --swath M         width of the camera footprint, m             [site.json patrol.swath_m, else 150]
  --agl M           patrol height above the ground, m            [site.json patrol.agl_m, else 60]
  --fresh-t S       the brain's promise: every sector seen within S seconds [600]
  --targets S,S…    freshness targets T to measure, seconds      [600,900,1200]
  --pads N          pads at every hub (more drones need more)    [as in site.json]
  --detector FILE   a boat-detector model (payloads/models/*.toml); without it: no boats
  --light L         day or evening, for the detector             [day]
  --boats N         boats that turn up during the run            [8]
  --boat-dwell S    how long a boat stays, seconds               [900]
  --circle S        how long a drone circles over an alarm, s    [60]
  --health DIR      the project whose health bounds the numbers are held against ([tool.rii] policy)
                                                                 [payloads/brain-v2]
  --out DIR         write trace.jsonl and summary.json there     [out/twin]
  --no-trace        write only summary.json
";

fn pair(s: &str) -> Result<(f64, f64), String> {
    let v: Vec<&str> = s.split(',').collect();
    if v.len() != 2 {
        return Err(format!(
            "expected two numbers separated by a comma, got '{s}'"
        ));
    }
    Ok((
        v[0].trim()
            .parse()
            .map_err(|_| format!("not a number: '{}'", v[0]))?,
        v[1].trim()
            .parse()
            .map_err(|_| format!("not a number: '{}'", v[1]))?,
    ))
}

fn num<T: std::str::FromStr>(name: &str, v: String) -> Result<T, String> {
    v.parse()
        .map_err(|_| format!("{name}: not a number: '{v}'"))
}

struct Args {
    cfg: Config,
    site: PathBuf,
    out: PathBuf,
    trace: bool,
    pads: Option<u8>,
    health: PathBuf,
    swath: Option<f64>,
    agl: Option<f64>,
}

fn parse() -> Result<Args, String> {
    let mut a = Args {
        cfg: Config::default(),
        site: PathBuf::from(twin::DEFAULT_SITE),
        out: PathBuf::from("out/twin"),
        trace: true,
        pads: None,
        health: PathBuf::from("payloads/brain-v2"),
        swath: None,
        agl: None,
    };
    let cfg = &mut a.cfg;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut val = |name: &str| args.next().ok_or(format!("{name} needs a value"));
        match arg.as_str() {
            "-h" | "--help" => {
                print!("{HELP}");
                std::process::exit(0);
            }
            "--site" => a.site = PathBuf::from(val("--site")?),
            "--out" => a.out = PathBuf::from(val("--out")?),
            "--no-trace" => a.trace = false,
            "--health" => a.health = PathBuf::from(val("--health")?),
            "--fleet" => {
                cfg.fleet = val("--fleet")?
                    .split(',')
                    .map(|s| {
                        Logic::parse(s.trim())
                            .ok_or(format!("unknown logic '{s}' (use v1, v2 or v3)"))
                    })
                    .collect::<Result<_, _>>()?
            }
            "--minutes" => cfg.minutes = num("--minutes", val("--minutes")?)?,
            "--wind" => {
                let (x, y) = pair(&val("--wind")?)?;
                cfg.wind = [x, y];
            }
            "--gust" => cfg.gust = num("--gust", val("--gust")?)?,
            "--seed" => cfg.seed = num("--seed", val("--seed")?)?,
            "--delay" => cfg.delay = pair(&val("--delay")?)?,
            "--loss" => cfg.loss = num("--loss", val("--loss")?)?,
            "--swath" => a.swath = Some(num("--swath", val("--swath")?)?),
            "--agl" => a.agl = Some(num("--agl", val("--agl")?)?),
            "--fresh-t" => cfg.params.fresh_t = num("--fresh-t", val("--fresh-t")?)?,
            "--targets" => {
                cfg.targets = val("--targets")?
                    .split(',')
                    .map(|s| num("--targets", s.trim().to_string()))
                    .collect::<Result<_, _>>()?
            }
            "--pads" => a.pads = Some(num("--pads", val("--pads")?)?),
            "--detector" => {
                cfg.detector = Some(Detector::load(&PathBuf::from(val("--detector")?))?)
            }
            "--light" => {
                let v = val("--light")?;
                cfg.light =
                    Light::parse(&v).ok_or(format!("--light: '{v}' (use day or evening)"))?;
            }
            "--boats" => cfg.boats = num("--boats", val("--boats")?)?,
            "--boat-dwell" => cfg.boat_dwell_s = num("--boat-dwell", val("--boat-dwell")?)?,
            "--circle" => cfg.circle_s = num("--circle", val("--circle")?)?,
            "--kill" => {
                let v = val("--kill")?;
                let (id, at) = v.split_once('@').ok_or("--kill expects ID@SECONDS")?;
                cfg.kill = Some((
                    id.parse().map_err(|_| "--kill: bad id".to_string())?,
                    at.parse().map_err(|_| "--kill: bad time".to_string())?,
                ));
            }
            other => return Err(format!("unknown option '{other}' (see --help)")),
        }
    }
    Ok(a)
}

/// An error that is the machine's, not the command line's (a folder that cannot be made, a full disk): say it and stop.
fn fail(msg: String) -> ! {
    eprintln!("twin: {msg}");
    std::process::exit(1)
}

fn main() {
    let Args {
        mut cfg,
        site: site_dir,
        out,
        trace: want_trace,
        pads,
        health,
        swath,
        agl,
    } = match parse() {
        Ok(v) => v,
        Err(e) => {
            eprintln!("twin: {e}");
            std::process::exit(2);
        }
    };
    let mut site = match load_site(&site_dir) {
        Ok(s) => s,
        Err(e) => {
            eprintln!(
                "twin: cannot load the site from {}: {e}",
                site_dir.display()
            );
            std::process::exit(1);
        }
    };
    // The site's operating point first, then what the command line says.
    if let Some((site_agl, site_swath)) = twin::site_operating_point(&site_dir) {
        cfg.params.agl = site_agl;
        cfg.params.swath = site_swath;
    }
    if let Some(v) = swath {
        cfg.params.swath = v;
    }
    if let Some(v) = agl {
        cfg.params.agl = v;
    }
    if let Some(n) = pads {
        let mut s = (*site).clone();
        s.hubs.iter_mut().for_each(|h| h.pads = n);
        site = std::sync::Arc::new(s);
    }
    if let Err(e) = twin::check(&site, &cfg) {
        eprintln!("twin: {e}");
        std::process::exit(2);
    }
    std::fs::create_dir_all(&out).unwrap_or_else(|e| {
        fail(format!(
            "cannot create the output folder {}: {e}",
            out.display()
        ))
    });
    let started = Instant::now();
    let outcome = if want_trace {
        let path = out.join("trace.jsonl");
        let mut w = BufWriter::new(
            std::fs::File::create(&path)
                .unwrap_or_else(|e| fail(format!("cannot create {}: {e}", path.display()))),
        );
        let o = run(site, &cfg, Some(&mut w));
        if let Some(e) = &o.trace_error {
            fail(format!("cannot write {}: {e}", path.display()));
        }
        w.flush()
            .unwrap_or_else(|e| fail(format!("cannot write {}: {e}", path.display())));
        o
    } else {
        run(site, &cfg, None)
    };
    let wall_ms = started.elapsed().as_secs_f64() * 1000.0;
    let mut summary = outcome.summary;
    summary["wall_ms"] = serde_json::json!((wall_ms * 10.0).round() / 10.0);
    summary["speedup"] = serde_json::json!((outcome.sim_seconds / (wall_ms / 1000.0)).round());
    let summary_path = out.join("summary.json");
    std::fs::write(
        &summary_path,
        serde_json::to_string_pretty(&summary).unwrap() + "\n",
    )
    .unwrap_or_else(|e| fail(format!("cannot write {}: {e}", summary_path.display())));

    let f = &summary["freshness_after_warmup"];
    println!("fleet            {}", summary["config"]["fleet"]);
    println!("after warm-up    mean age {} s · 95 % of every sector seen within {} s · all sectors fresh {} of the time", f["mean_weighted_age_s"], f["worst_sector_p95_age_s"], f["all_sectors_fresh_share"]);
    let targets: Vec<String> = summary["fresh_targets"]["targets"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|t| format!("T {} s → {}", t["target_s"], t["all_sectors_fresh_share"]))
        .collect();
    println!(
        "all fresh within {} (from second {})",
        targets.join(" · "),
        summary["fresh_targets"]["window_from_s"]
    );
    println!(
        "landings         min charge {} · empty batteries {}",
        summary["min_landing_battery"], summary["empty_battery_landings"]
    );
    println!(
        "fleet rules      min in the air {} · double-owned sector {} s",
        summary["min_airborne_after_first_minute"], summary["sector_double_owner_s"]
    );
    let d = &summary["detector"];
    if !d.is_null() {
        println!(
            "detector         {} in the {} · boats {} found {} missed {} · mean time to find {} s · false alarms {} ({} per sortie) · circling {} s",
            d["model"], d["light"], d["boats"], d["detected"], d["missed"], d["mean_time_to_detect_s"], d["false_alarms"], d["false_alarms_per_sortie"], d["circling_s"]
        );
    }
    println!(
        "{} simulated minutes in {:.0} ms  →  {}",
        cfg.minutes,
        wall_ms,
        out.join("summary.json").display()
    );

    // Every number against its bound, and one line of verdict.
    println!();
    match rii_proto::read_project(&health) {
        Ok(m) if !m.health.is_empty() => {
            let color = std::io::stdout().is_terminal() && std::env::var_os("NO_COLOR").is_none();
            let r = report::health(&summary, &m.health, color);
            println!(
                "health against the bounds of {} (its [tool.rii] policy)",
                health.display()
            );
            for l in &r.lines {
                println!("  {l}");
            }
            println!("{}", r.verdict);
        }
        Ok(_) => println!("no bounds: {} names no health bounds", health.display()),
        Err(e) => println!("no bounds to hold the numbers against: {e:#}"),
    }
}
