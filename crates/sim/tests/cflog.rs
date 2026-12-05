//! The Crazyflie SD-deck log reader and the REF-imu analysis (session 17, #42; new file). Every log here is an in-memory
//! fixture from `encode_fixture`, marked `synthetic_fixture`; none is written to the repo. A round trip only shows the
//! reader agrees with its own encoder. Agreement with Bitcraze's decoder was checked once in session 17 (BUILDLOG).
use murmur_sim::cflog::*;
use murmur_sim::refbench::*;
use murmur_sim::Rng;

fn v(n: &str, ty: VarType) -> Var {
    Var { name: n.into(), ty }
}

fn every_type() -> EventType {
    EventType {
        id: 0xFFFF,
        name: "fixedFrequency".into(),
        vars: vec![v("a", VarType::U8), v("b", VarType::I8), v("c", VarType::U16), v("d", VarType::I16), v("e", VarType::U32), v("f", VarType::I32), v("g", VarType::F32), v("h", VarType::F16)],
    }
}

fn rows(n: u64) -> Vec<(u16, u64, Vec<f64>)> {
    (0..n).map(|k| {
        let x = k as f64;
        (0xFFFF, 5_000_000 + 1000 * k, vec![x, -x, 1000.0 * x, -500.0 * x, 3e9 + x, -2e9 + x, 0.125 * x - 3.0, 0.5 * x])
    }).collect()
}

#[test]
fn crc32_is_zlibs() {
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    assert_eq!(crc32(b""), 0);
    let b = encode_fixture(2, &[every_type()], &rows(3));
    let n = b.len() - 4;
    assert_eq!(crc32(&b[..n]), u32::from_le_bytes([b[n], b[n + 1], b[n + 2], b[n + 3]]));
}

#[test]
fn every_type_round_trips_in_both_versions() {
    for version in [1u16, 2] {
        let want = rows(40);
        let log = parse(&encode_fixture(version, &[every_type()], &want), ReadMode::Strict).unwrap();
        assert_eq!(log.version, version);
        assert!(log.crc.is_some() && !log.truncated && log.synthetic());
        let (e, s) = log.event("fixedFrequency").unwrap();
        assert_eq!(e, &every_type());
        assert_eq!(s.t_us.len(), 40);
        for (r, (_, t, vals)) in want.iter().enumerate() {
            // Version 1 stores ms.
            assert_eq!(s.t_us[r], if version == 1 { t / 1000 * 1000 } else { *t });
            for (j, x) in vals.iter().enumerate() {
                let got = s.cols[j][r];
                let exact = if e.vars[j].ty == VarType::F32 { (*x as f32) as f64 } else { *x };
                assert_eq!(got, exact, "version {version} row {r} {}", e.vars[j].name);
            }
        }
        assert_eq!(log.column("fixedFrequency", "g").unwrap().1[8], -2.0);
        assert!(log.column("fixedFrequency", "nope").is_none() && log.column("other", "a").is_none());
    }
}

#[test]
fn half_floats_decode_by_the_standard() {
    for (h, x) in [(0x3c00u16, 1.0), (0xc000, -2.0), (0x7bff, 65504.0), (0x0001, 2f64.powi(-24)), (0x3555, 0.333251953125), (0x0000, 0.0)] {
        assert_eq!(f16_to_f64(h), x, "{h:04x}");
        assert_eq!(f64_to_f16(x), h, "{x}");
    }
    assert_eq!(f16_to_f64(0x7c00), f64::INFINITY);
    assert!(f16_to_f64(0x7e00).is_nan());
}

#[test]
fn a_bad_log_fails_closed() {
    let good = encode_fixture(2, &[every_type()], &rows(10));
    let strict = |b: &[u8]| parse(b, ReadMode::Strict);
    assert!(strict(&good).is_ok());
    let mut b = good.clone();
    b[0] = 0xBD;
    assert_eq!(strict(&b).unwrap_err(), Error::Magic(0xBD));
    // A flipped byte in a record: the CRC fails strict; lenient reads it and marks it truncated.
    let mut b = good.clone();
    let k = b.len() - 20;
    b[k] ^= 0x40;
    assert!(matches!(strict(&b), Err(Error::Crc { .. })));
    assert!(parse(&b, ReadMode::AllowTruncated).unwrap().truncated);
    // Power lost mid-record: no CRC, a partial last record.
    let cut = &good[..good.len() - 10];
    assert!(strict(cut).is_err());
    let lenient = parse(cut, ReadMode::AllowTruncated).unwrap();
    assert!(lenient.truncated && lenient.crc.is_none());
    assert_eq!(lenient.event("fixedFrequency").unwrap().1.t_us.len(), 9);
    // A version the format does not have, an unknown type character, a variable that is not name(t), a duplicate id.
    let with_crc = |mut b: Vec<u8>| {
        let n = b.len() - 4;
        let c = crc32(&b[..n]);
        b[n..].copy_from_slice(&c.to_le_bytes());
        b
    };
    let mut b = good.clone();
    b[1] = 3;
    assert_eq!(strict(&with_crc(b)).unwrap_err(), Error::Version(3));
    let bad_type = EventType { vars: vec![v("a", VarType::U8)], ..every_type() };
    let b = encode_fixture(2, &[bad_type], &[(0xFFFF, 0, vec![1.0])]);
    let i = b.windows(4).position(|w| w == b"a(B)").unwrap();
    let mut q = b.clone();
    q[i + 2] = b'q';
    assert!(matches!(strict(&with_crc(q)), Err(Error::UnknownType { .. })));
    let mut q = b.clone();
    q[i + 1] = b'[';
    assert!(matches!(strict(&with_crc(q)), Err(Error::Header(_))));
    let dup = encode_fixture(2, &[every_type(), every_type()], &[]);
    assert_eq!(strict(&dup).unwrap_err(), Error::DuplicateEvent(0xFFFF));
    // A record whose id is not in the header.
    let mut b = good.clone();
    let first = b.len() - 4 - 10 * (2 + 8 + 1 + 1 + 2 + 2 + 4 + 4 + 4 + 2);
    b[first] = 0x34;
    let b = with_crc(b);
    assert!(matches!(strict(&b), Err(Error::UnknownEvent { id: 0xFF34, .. })));
}

#[test]
fn gaps_count_the_missing_samples_and_the_checks_void_on_them() {
    let ff = EventType { id: 0xFFFF, name: "fixedFrequency".into(), vars: IMU_VARS.iter().map(|n| v(n, VarType::F32)).collect() };
    let mut recs: Vec<(u16, u64, Vec<f64>)> = (0..10_000u64).map(|k| (0xFFFF, 1000 * k, vec![0.0, 0.0, 0.0, 0.0, 0.0, 1.0])).collect();
    let all = parse(&encode_fixture(2, std::slice::from_ref(&ff), &recs), ReadMode::Strict).unwrap();
    assert_eq!(all.gaps("fixedFrequency", 1000, 1.5).unwrap().missing, 0);
    assert_eq!(check(&all, &IMU_VARS, true), Ok(()));
    assert_eq!(check(&all, &IMU_VARS, false), Err(Void::Synthetic));
    assert_eq!(check(&all, &["baro.temp"], true), Err(Void::MissingVar("baro.temp".into())));
    // 10 missing of 10,000 is 0.1%: allowed. One more is not.
    let drop = |n: usize, recs: &mut Vec<(u16, u64, Vec<f64>)>| {
        for _ in 0..n {
            recs.remove(5000);
        }
    };
    drop(10, &mut recs);
    let log = parse(&encode_fixture(2, std::slice::from_ref(&ff), &recs), ReadMode::Strict).unwrap();
    let g = log.gaps("fixedFrequency", 1000, 1.5).unwrap();
    assert_eq!((g.missing, g.max_step_us), (10, 11_000));
    assert_eq!(check(&log, &IMU_VARS, true), Ok(()));
    recs.remove(100);
    let log = parse(&encode_fixture(2, std::slice::from_ref(&ff), &recs), ReadMode::Strict).unwrap();
    assert!(matches!(check(&log, &IMU_VARS, true), Err(Void::Gaps(_))));
    // A timestamp going backwards voids too.
    let mut back = recs.clone();
    back[200].1 = 0;
    let log = parse(&encode_fixture(2, &[ff], &back), ReadMode::Strict).unwrap();
    assert!(matches!(check(&log, &IMU_VARS, true), Err(Void::Backwards(_))));
}

#[test]
fn the_allan_deviation_recovers_a_known_white_noise_density_and_a_random_walk_slope() {
    // White rate noise of density N = 0.01 /sqrt(Hz) at 1 kHz: per-sample sd N sqrt(1000). 30 min.
    let (dt, n_density): (f64, f64) = (0.001, 0.01);
    let mut r = Rng::new(17);
    let x: Vec<f64> = (0..1_800_000).map(|_| r.gauss() as f64 * n_density / dt.sqrt()).collect();
    let d = density(&x, dt);
    let n = d.n.expect("white noise has slope -0.5");
    assert!((n / n_density - 1.0).abs() < 0.05, "N {n} want {n_density} (sigma(0.1) {} slope {})", d.sigma_01, d.slope);
    assert!((d.slope + 0.5).abs() < 0.05, "slope {}", d.slope);
    // A random walk (the integral of white noise) has slope +0.5: no white-noise density.
    let mut acc = 0.0;
    let walk: Vec<f64> = x.iter().take(600_000).map(|v| {
        acc += v * dt;
        acc
    }).collect();
    let w = density(&walk, dt);
    assert!(w.n.is_none() && (w.slope - 0.5).abs() < 0.1, "slope {}", w.slope);
    // A constant has no Allan deviation; too short a record gives NaN, not a number.
    assert!(allan(&[0.3; 5000], dt, 100) < 1e-12);
    assert!(allan(&x[..100], dt, 100).is_nan());
}

#[test]
fn the_still_analysis_converts_units_and_refuses_what_it_should() {
    // 300 s at 1 kHz: gyro in deg/s with bias 0.5 deg/s and per-sample sd 0.2 deg/s; acc in g, sd 0.002 g, z = 1 g.
    let ff = EventType { id: 0xFFFF, name: "fixedFrequency".into(), vars: IMU_VARS.iter().map(|n| v(n, VarType::F32)).collect() };
    let mut r = Rng::new(23);
    let mut g = |m: f64, s: f64| m + r.gauss() as f64 * s;
    let recs: Vec<(u16, u64, Vec<f64>)> = (0..300_000u64).map(|k| (0xFFFF, 1000 * k, vec![g(0.5, 0.2), g(-0.5, 0.2), g(0.0, 0.2), g(0.0, 0.002), g(0.0, 0.002), g(1.0, 0.002)])).collect();
    let log = parse(&encode_fixture(2, std::slice::from_ref(&ff), &recs), ReadMode::Strict).unwrap();
    assert_eq!(imu_still(&log, false), Err(Void::Synthetic));
    let s = imu_still(&log, true).unwrap();
    let rad = std::f64::consts::PI / 180.0;
    assert_eq!(s.samples, 300_000);
    assert!((s.gyro[0].mean - 0.5 * rad).abs() < 1e-4 && (s.gyro[1].mean + 0.5 * rad).abs() < 1e-4);
    assert!((s.acc[2].mean - G).abs() < 1e-3);
    for a in s.gyro {
        let p = a.per_sample.expect("white");
        assert!((p / (0.2 * rad) - 1.0).abs() < 0.10, "gyro per-sample {p} want {}", 0.2 * rad);
    }
    for a in s.acc {
        let p = a.per_sample.expect("white");
        assert!((p / (0.002 * G) - 1.0).abs() < 0.10, "acc per-sample {p} want {}", 0.002 * G);
    }
    assert!(s.temp.is_none());
    // Under 20 s is too short.
    let short = parse(&encode_fixture(2, &[ff], &recs[..10_000]), ReadMode::Strict).unwrap();
    assert!(matches!(imu_still(&short, true), Err(Void::TooShort { .. })));
}

#[test]
fn six_faces_give_half_the_sum_in_metres_per_second_squared() {
    let b = accel_bias([(1.02, -0.98), (0.99, -1.01), (1.0, -1.0)]);
    assert!((b[0] - 0.02 * G).abs() < 1e-12 && (b[1] + 0.01 * G).abs() < 1e-12 && b[2].abs() < 1e-12, "{b:?}");
}

#[test]
#[should_panic(expected = "does not fit i16")]
fn the_fixture_encoder_refuses_a_value_its_type_cannot_hold() {
    // Found in session 17: -33000 in an i16 used to be stored as -32768, silently.
    let e = EventType { id: 0xFFFF, name: "fixedFrequency".into(), vars: vec![v("d", VarType::I16)] };
    encode_fixture(2, &[e], &[(0xFFFF, 0, vec![-33000.0])]);
}
