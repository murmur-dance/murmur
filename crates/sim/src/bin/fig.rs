//! Figure generator for the posts (#32): `fig --list`, `fig <name> <outdir>`, `fig all <outdir>`. Writes
//! `<outdir>/<name>.svg` and `<name>.md` (the table view: every plotted value) and prints the provenance line. Exit 2 on
//! bad arguments, 1 if a figure cannot be built from the record (fail closed).
use murmur_sim::fig::{build, Prov, DEFS, MORE};
use std::{env, fs, path::Path, process::exit};

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.first().map(|a| a == "--list").unwrap_or(false) {
        for d in DEFS.iter().chain(MORE.iter()) {
            println!("{:<22} {}", d.name, d.about);
        }
        return;
    }
    let (Some(name), Some(out)) = (args.first(), args.get(1)) else {
        eprintln!("usage: fig --list | fig <name>|all <outdir>");
        exit(2);
    };
    println!("fig | {}", murmur_sim::provenance::line());
    let prov = Prov::from_git();
    let names: Vec<&str> = if name == "all" { DEFS.iter().chain(MORE.iter()).map(|d| d.name).collect() } else { vec![name.as_str()] };
    if fs::create_dir_all(out).is_err() {
        eprintln!("cannot create {out}");
        exit(2);
    }
    for n in names {
        match build(n, &prov) {
            Ok(f) => {
                let dir = Path::new(out);
                if fs::write(dir.join(format!("{n}.svg")), &f.svg).is_err() || fs::write(dir.join(format!("{n}.md")), &f.table).is_err() {
                    eprintln!("cannot write {n} to {out}");
                    exit(2);
                }
                println!("{n}: {} bytes, {} marked values\n{}", f.svg.len(), f.points.len(), f.table);
            }
            Err(e) => {
                eprintln!("{n}: {e}");
                exit(1);
            }
        }
    }
}
