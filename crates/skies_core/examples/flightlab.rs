//! Headless flight lab: runs scripted scenarios through the real simulation and prints the
//! key metrics plus text plots (speed, altitude, alpha, G ...). Optionally writes CSV.
//!
//! ```text
//! cargo run --release -p skies_core --example flightlab -- [scenario] [--csv DIR] [--plot col,col]
//! scenarios: all (default), takeoff, takeoff-dry, takeoff-rolling, level, perturb, turn, turn-nolim, stall,
//!            brakes, brakes-mil, landing, drop-soft, drop-hard, drop-gearup, topspeed, roll,
//!            stallspeed, stallspeed-landing
//! ```
use skies_core::lab::{self, Run, Sample};
use skies_core::terrain::Terrain;
use std::sync::Arc;

fn column(s: &Sample, name: &str) -> f32 {
    match name {
        "dist" => s.dist,
        "alt" => s.alt,
        "agl" => s.agl,
        "ias" | "ias_kmh" => s.ias_kmh,
        "mach" => s.mach,
        "alpha" => s.alpha,
        "beta" => s.beta,
        "nz" | "g" => s.nz,
        "pitch" => s.pitch,
        "bank" => s.bank,
        "heading" => s.heading,
        "vs" => s.vs,
        "q" => s.q,
        "p" => s.p,
        "r" => s.r,
        "throttle" => s.throttle,
        "thrust" => s.thrust_kn,
        "stick" => s.stick_pitch,
        "roll_stick" => s.stick_roll,
        "yaw_stick" => s.stick_yaw,
        "stall" => s.stall,
        "grey" => s.grey,
        _ => f32::NAN,
    }
}

/// A text plot of one column over time (width x height characters)
fn plot(run: &Run, col: &str, width: usize, height: usize) -> String {
    let v: Vec<(f32, f32)> = run.samples.iter().map(|s| (s.t, column(s, col))).filter(|p| p.1.is_finite()).collect();
    if v.len() < 2 {
        return String::new();
    }
    let (t0, t1) = (v[0].0, v[v.len() - 1].0);
    let lo = v.iter().map(|p| p.1).fold(f32::MAX, f32::min);
    let hi = v.iter().map(|p| p.1).fold(f32::MIN, f32::max);
    let span = if hi - lo < 1e-6 { 1.0 } else { hi - lo };
    let mut grid = vec![vec![' '; width]; height];
    for &(t, y) in &v {
        let x = (((t - t0) / (t1 - t0).max(1e-6)) * (width - 1) as f32).round() as usize;
        let r = (((y - lo) / span) * (height - 1) as f32).round() as usize;
        grid[height - 1 - r.min(height - 1)][x.min(width - 1)] = '*';
    }
    // zero line
    if lo < 0.0 && hi > 0.0 {
        let r = height - 1 - (((0.0 - lo) / span) * (height - 1) as f32).round() as usize;
        for c in grid[r].iter_mut() {
            if *c == ' ' {
                *c = '-';
            }
        }
    }
    let mut out = format!("  {col}  [{lo:.1} .. {hi:.1}]   t = {t0:.0} .. {t1:.0} s\n");
    for (i, row) in grid.iter().enumerate() {
        let label = if i == 0 { format!("{hi:>8.1}") } else if i == height - 1 { format!("{lo:>8.1}") } else { " ".repeat(8) };
        out += &format!("{label} |{}\n", row.iter().collect::<String>());
    }
    out
}

fn default_plots(name: &str) -> &'static [&'static str] {
    if name.starts_with("takeoff") {
        &["ias", "alt", "pitch", "alpha"]
    } else if name.contains("level") {
        &["alt", "ias", "pitch", "bank", "q"]
    } else if name.contains("doublets") {
        &["q", "p", "r", "bank"]
    } else if name.contains("turn") {
        &["ias", "nz", "alpha", "alt", "grey"]
    } else if name.contains("stall and") {
        &["ias", "alpha", "pitch", "q", "alt", "bank"]
    } else if name.contains("brakes") {
        &["dist", "vs"]
    } else if name.contains("landing") {
        &["alt", "agl", "ias", "vs", "alpha"]
    } else if name.contains("top speed") {
        &["ias", "mach"]
    } else if name.contains("roll") {
        &["p", "bank"]
    } else if name.contains("stall speed") {
        &["ias", "alpha", "alt"]
    } else {
        &["ias", "alt"]
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut scenario = "all".to_string();
    let mut csv_dir: Option<String> = None;
    let mut plots: Option<Vec<String>> = None;
    let mut quiet = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--csv" => {
                csv_dir = args.get(i + 1).cloned();
                i += 1;
            }
            "--plot" => {
                plots = args.get(i + 1).map(|s| s.split(',').map(|x| x.to_string()).collect());
                i += 1;
            }
            "--quiet" | "-q" => quiet = true,
            s => scenario = s.to_string(),
        }
        i += 1;
    }
    let t0 = std::time::Instant::now();
    {
        let p = skies_core::params::AircraftParams::default();
        let np = p.neutral_point();
        let tw = p.thrust_ab / (p.mass * skies_core::atmosphere::GRAVITY);
        println!("neutral point {np:.3} m aft of CG, static margin {:.1}% MAC, T/W {tw:.2} (AB) {:.2} (dry)\n", np / p.mac * 100.0, p.thrust_dry / (p.mass * skies_core::atmosphere::GRAVITY));
    }
    let terrain = Arc::new(Terrain::generate(7));
    if scenario == "polar" {
        // quasi-static lift curve and trim (clean and landing flaps)
        let terrain = lab::flat_terrain();
        for flaps in [0u8, 2] {
            let mut l = lab::Lab::in_air("polar", terrain.clone(), glam::Vec3::new(0.0, 1000.0, 0.0), 90.0, 500.0);
            l.world.aircraft.surfaces.flap = l.world.aircraft.params.flap_detents[flaps as usize];
            let a = l.ac();
            let s = a.params.wing_area;
            let w = a.params.mass * skies_core::atmosphere::GRAVITY;
            println!("flaps {flaps}:  alpha   CL(ref {s} m2)  trim stab   stick   1G speed (km/h IAS)");
            for i in 0..=25 {
                let al = (i as f32 * 2.0).to_radians();
                let st = a.trim_stab(al);
                let (lift, _) = a.static_aero(al, st);
                let v = if lift > 0.0 { (2.0 * w / (1.225 * lift)).sqrt() * 3.6 } else { f32::NAN };
                println!("        {:5.1}   {:6.3}         {:6.1}      {:5.2}   {:6.0}", al.to_degrees(), lift / s, st.to_degrees(), a.stick_for_stab(st), v);
            }
        }
        return;
    }
    let runs: Vec<Run> = match scenario.as_str() {
        "all" => lab::all(terrain),
        "takeoff" => vec![lab::takeoff(terrain, true)],
        "takeoff-dry" => vec![lab::takeoff(terrain, false)],
        "takeoff-rolling" => vec![lab::takeoff_rolling(terrain.clone(), true), lab::takeoff_rolling(terrain, false)],
        "level" => vec![lab::level_flight(600.0, 3000.0, 60.0)],
        "perturb" => vec![lab::perturbations(550.0, 3000.0)],
        "turn" => vec![lab::hard_turn(750.0, 3000.0, true)],
        "turn-nolim" => vec![lab::hard_turn(750.0, 3000.0, false)],
        "stall" => vec![lab::stall(3000.0)],
        "brakes" => vec![lab::brakes(terrain, 0.0, 20.0)],
        "brakes-mil" => vec![lab::brakes(terrain, 0.85, 20.0)],
        "landing" => vec![lab::landing(terrain)],
        "drop-soft" => vec![lab::touchdown_drop(terrain, 2.0, true)],
        "drop-hard" => vec![lab::touchdown_drop(terrain, 6.0, true)],
        "drop-gearup" => vec![lab::touchdown_drop(terrain, 1.0, false)],
        "topspeed" => vec![lab::top_speed(300.0, 120.0)],
        "roll" => vec![lab::roll_rate(600.0, 3000.0)],
        "stallspeed" => vec![lab::stall_speed(0, false)],
        "stallspeed-landing" => vec![lab::stall_speed(2, true)],
        other => {
            eprintln!("unknown scenario {other}");
            std::process::exit(2);
        }
    };
    for (n, run) in runs.iter().enumerate() {
        println!("{}", run.summary());
        if !quiet {
            for e in run.events.iter().take(12) {
                println!("    {e}");
            }
            let cols: Vec<String> = plots.clone().unwrap_or_else(|| default_plots(&run.name).iter().map(|s| s.to_string()).collect());
            for c in &cols {
                print!("{}", plot(run, c, 96, 12));
            }
            println!();
        }
        if let Some(dir) = &csv_dir {
            let path = format!("{dir}/{:02}_{}.csv", n, run.name.replace([' ', '(', ')', ','], "_"));
            let mut s = String::from(Sample::HEADER);
            s.push('\n');
            for smp in &run.samples {
                s += &smp.csv();
                s.push('\n');
            }
            std::fs::write(&path, s).expect("write csv");
            println!("  wrote {path}");
        }
    }
    eprintln!("({:.1} s)", t0.elapsed().as_secs_f32());
}
