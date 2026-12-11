//! E9-sim-pos (session 21, #52): throw recovery that a position estimate can fail. Registered in docs/EXPERIMENTS.md
//! (commit f21d3cb) before this binary existed. Domain: closed loop estimated-state sim; reference and control runs fly
//! the position controller on the truth (attitude still estimated). IMU-, Lighthouse- and hand-model sim, every number
//! PLACEHOLDER. Controls K0-K4 (mismatch: VOID, exit code 2, before any row or line is printed). E2-sim-out's throws
//! (`bin/pos_out`, `bin/pos_bias`), unchanged; each is flown twice, on the estimate and on the truth (p_ref).
use murmur_core::biaspos::BiasPosParams;
use murmur_core::position::PosEstParams;
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;
use murmur_sim::exp::throw_pos::*;

fn main() {
    let t_start = std::time::Instant::now();
    if std::env::args().any(|a| a == "--diag") {
        diag();
        println!("elapsed {:.1} s", t_start.elapsed().as_secs_f64());
        return;
    }
    let lh0 = lh_flight();
    println!(
        "E9-sim-pos | domain: closed loop estimated-state sim; reference and control runs fly the position controller on the truth (attitude estimated); \
         IMU-, Lighthouse- and hand-model sim; every parameter PLACEHOLDER | {}",
        provenance::line()
    );
    println!(
        "tilt mode {:?} | bias mode {:?} | E2 mode {:?}",
        TiltPosParams { sigma: lh0.fix.sigma, accel_psd: QA, ..TiltPosParams::default() },
        BiasPosParams { sigma: lh0.fix.sigma, accel_psd: QA, ..BiasPosParams::default() },
        PosEstParams { sigma: lh0.fix.sigma, accel_psd: QA_E2, ..PosEstParams::default() },
    );
    println!(
        "T: n={N}, IC seed {IC_SEED}, release {:?} m, setpoint z 1.5 m, 8 s, arm delays {DELAYS:?} s; hand (PLACEHOLDER) hold 3.0 s, turn 1.0 s, \
         wind-up T_w 0.3 s A 0.5 g Om 4 rad/s (dirs seed {HAND_DIR_SEED}); cover f {F_COVER} (seed {COVER_SEED}) and all over the last L s; \
         seeds pre-release gyro {PRE_GYRO_SEED} accel {PRE_ACCEL_SEED} Lighthouse {LH_PRE_SEED}, flight gyro {FLIGHT_GYRO_SEED} accel {FLIGHT_ACCEL_SEED} \
         Lighthouse {LH_FLIGHT_SEED}, dropout {DROPOUT} s; bias along the throw's draw of Rng({BIAS_DIR_SEED}); IMU noise {NOISE}",
        p_release()
    );
    println!("D = max |p - p_ref| from the arm delay to 8 s, p_ref = the same throw with the controller on the true position; ok_pos = E9's ok and D < {} mm", mm(L_POS));

    let list: Vec<(&str, Tc)> = list();
    let ds = draws();
    let rows: Vec<TRow> = std::thread::scope(|sc| {
        let dsr = &ds;
        let h: Vec<_> = list.iter().map(|&(_, c)| sc.spawn(move || run_row(c, dsr))).collect();
        h.into_iter().map(|x| x.join().unwrap()).collect()
    });
    let row = |name: &str| &rows[list.iter().position(|(n, _)| *n == name).unwrap()];

    // ---- Controls.
    let mut void = Vec::new();
    println!("\ncontrols");
    let mut k0 = true;
    // K0's references: E2-sim-out's and E2-sim-bias's T rows, run by `bin/pos_out`'s and `bin/pos_bias`'s harnesses at
    // this commit (session 31, #50; until then the printed values were pinned here).
    let e2 = refrows::E2Rows::run(&refrows::E2Names {
        out_t: &["T tilt L=0", "T tilt L=1", "T E2 mode L=0"],
        bias_t: &["T bias mode L=0", "T bias mode L=1"],
        ..Default::default()
    });
    let k0_ref = [
        ("tilt L=0", e2.out_ok("T tilt L=0"), e2.out_arm("T tilt L=0")),
        ("tilt L=1", e2.out_ok("T tilt L=1"), e2.out_arm("T tilt L=1")),
        ("bias L=0", e2.bias_ok("T bias mode L=0"), e2.bias_arm("T bias mode L=0")),
        ("bias L=1", e2.bias_ok("T bias mode L=1"), e2.bias_arm("T bias mode L=1")),
        ("E2 L=0", e2.out_ok("T E2 mode L=0"), e2.out_arm("T E2 mode L=0")),
    ];
    for (name, want_ok, want) in k0_ref {
        let r = row(name);
        let got: Vec<String> = (0..3).map(|j| format!("{:.2}", mm(p95(&r.e_arm[j])))).collect();
        let ok = r.ok == want_ok && got.iter().zip(&want).all(|(g, w)| g == w);
        k0 &= ok;
        println!("K0 {name}: E9 ok {:?} (printed {want_ok:?}), |e| at arming p95 {got:?} mm (printed {want:?}): {}", r.ok, if ok { "ok" } else { "MISMATCH" });
    }
    if !k0 {
        void.push("K0");
    }
    let k1 = row("K1 truth +0.02 m").ok_pos;
    let k1_ok = k1.iter().all(|&n| n >= LINE_OK);
    println!("K1 truth + 0.02 m: ok_pos {k1:?}, each >= {LINE_OK}: {}", if k1_ok { "ok" } else { "MISMATCH" });
    if !k1_ok {
        void.push("K1");
    }
    let k2r = row("K2 truth +0.08 m");
    let k2_ok = k2r.ok_pos.iter().all(|&n| n < LINE_OK);
    println!("K2 truth + 0.08 m: ok_pos {:?}, each < {LINE_OK}: {} | E9's ok for the same runs {:?}", k2r.ok_pos, if k2_ok { "ok" } else { "MISMATCH" }, k2r.ok);
    if !k2_ok {
        void.push("K2");
    }
    let k3 = row("K3 tilt +0.08 m").ok_pos;
    let k3_ok = k3.iter().all(|&n| n < LINE_OK);
    println!("K3 tilt mode + 0.08 m: ok_pos {k3:?}, each < {LINE_OK}: {}", if k3_ok { "ok" } else { "MISMATCH" });
    if !k3_ok {
        void.push("K3");
    }
    let k4 = row("tilt L=0").differ;
    println!("K4 tilt mode L = 0 at 100 ms, closed loop differs from p_ref: {k4} of {N}: {}", if k4 == N { "ok" } else { "MISMATCH" });
    if k4 != N {
        void.push("K4");
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }

    // ---- Rows.
    println!("\nrows ({N} throws per cell)");
    for (n, _) in &list {
        print_row(n, row(n));
    }

    // ---- Lines.
    println!("\nlines");
    let mut all = true;
    for (p, mode) in [("P1", "tilt"), ("P2", "bias")] {
        for l in ["0", "1"] {
            let r = row(&format!("{mode} L={l}"));
            let ok = r.ok_pos.iter().all(|&n| n >= LINE_OK);
            all &= ok;
            println!("{p} {mode} mode, zero bias, L = {l} s: ok_pos {:?} of {N} at {DELAYS:?} s, each >= {LINE_OK}: {}", r.ok_pos, if ok { "PASS" } else { "FAIL" });
        }
    }
    println!("E9-sim-pos: {}", if all { "PASS" } else { "not PASS" });
    println!("elapsed {:.1} s", t_start.elapsed().as_secs_f64());
}
