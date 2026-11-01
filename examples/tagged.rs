//! Checks `CHANGED | TAGGED` requests against a running sim: asks for a few SimVars every
//! sim frame and prints, for the first messages, which datums arrived and their values.
//!
//! ```text
//! cargo run --example tagged -- [--messages 20]
//! ```

use simplesimconnect::*;
use std::time::{Duration, Instant};

const SIMVARS: &[(&str, &str, f32)] = &[
    ("SIMULATION TIME", "seconds", 0.0),
    ("PLANE LATITUDE", "degrees", 5e-8),
    ("PLANE ALTITUDE", "feet", 0.05),
    ("PLANE BANK DEGREES", "degrees", 0.005),
    ("LIGHT LANDING", "bool", 0.5),
];

fn main() -> anyhow::Result<()> {
    let mut wanted = 20usize;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--messages" => wanted = args.next().and_then(|v| v.parse().ok()).expect("--messages N"),
            other => anyhow::bail!("unknown argument {other}"),
        }
    }

    let sc = SimConnect::open("simplesimconnect tagged example")?;
    for (n, (name, unit, epsilon)) in SIMVARS.iter().enumerate() {
        // Datum ids out of order and sparse, so a misparse shows.
        sc.add_tagged_f64_to_data_definition(1, name, unit, *epsilon, 100 + 7 * n as DWORD)?;
    }
    sc.request_data_on_sim_object_with_flags(
        1,
        1,
        OBJECT_ID_USER,
        PERIOD_SIM_FRAME,
        DATA_REQUEST_FLAG_CHANGED | DATA_REQUEST_FLAG_TAGGED,
    )?;

    let start = Instant::now();
    let (mut seen, mut bad) = (0usize, 0usize);
    while seen < wanted && start.elapsed() < Duration::from_secs(60) {
        let Some(msg) = sc.get_next_dispatch()? else {
            std::thread::sleep(Duration::from_millis(1));
            continue;
        };
        if let Some(info) = msg.as_open() {
            println!("connected to {} {:?}", info.application_name, info.version);
        }
        if let Some(e) = msg.as_exception() {
            println!("exception {} (send {}, index {})", e.exception, e.send_id, e.index);
        }
        let Some(data) = msg.as_tagged_f64() else { continue };
        seen += 1;
        let line: Vec<String> = data
            .iter()
            .map(|(id, v)| {
                let known = id.checked_sub(100).filter(|d| d % 7 == 0).map(|d| d / 7);
                match known.and_then(|n| SIMVARS.get(n as usize)) {
                    Some((name, ..)) => format!("{name}={v:.7}"),
                    None => {
                        bad += 1;
                        format!("?{id}={v}")
                    }
                }
            })
            .collect();
        println!("{:>4} ms  {} datums: {}", start.elapsed().as_millis(), data.len(), line.join(", "));
    }
    println!("{seen} messages, {bad} unknown datum ids");
    anyhow::ensure!(seen > 0, "no data: is a flight loaded?");
    anyhow::ensure!(bad == 0, "tagged data misparsed");
    Ok(())
}
