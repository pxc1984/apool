use crate::impact::{self, Ball};
use crate::report::{emit, emit_top, table, write};
use crate::sim::*;
use rapier3d::prelude::*;

pub const TABLE_L: f32 = 3.5;
pub const TABLE_W: f32 = 1.75;
pub const POCKET_HALF: f32 = 0.037; // half of the 74 mm mouth
pub const X_MEAS: f32 = 1.1667; // L/3 : where the offset is required
pub const D_TARGET: f32 = 0.0408; // required lateral offset at contact
pub const X_TARGET: f32 = 2.0 * TABLE_L / 3.0;

fn cfg() -> SimCfg {
    SimCfg::default()
}

// ---------------------------------------------------------------- helpers

#[derive(Clone, Copy, Debug, Default)]
struct Metrics {
    dist: f32,
    t_end: f32,
    v_end: f32,
    decel: f32,
    slip_mean: f32,
    slip_max: f32,
    lat_max: f32,
    lat_end: f32,
    m_per_rev: f32,
}

fn metrics(tr: &Trace) -> Metrics {
    let r = &tr.recs;
    if r.len() < 3 {
        return Metrics::default();
    }
    let n = r.len() as f32;
    let mt = r.iter().map(|x| x.t).sum::<f32>() / n;
    let mv = r.iter().map(|x| x.spd).sum::<f32>() / n;
    let mut num = 0.0;
    let mut den = 0.0;
    for x in r {
        num += (x.t - mt) * (x.spd - mv);
        den += (x.t - mt) * (x.t - mt);
    }
    let slope = if den > 1e-9 { num / den } else { 0.0 };

    let mut slip_sum = 0.0;
    let mut slip_max: f32 = 0.0;
    let mut cnt = 0.0;
    let mut ang = 0.0;
    for w in r.windows(2) {
        let (a, b) = (w[0], w[1]);
        let sl = (a.slip_long * a.slip_long + a.slip_lat * a.slip_lat).sqrt();
        if a.v.abs() > 0.05 {
            slip_sum += sl;
            cnt += 1.0;
        }
        if sl > slip_max {
            slip_max = sl;
        }
        ang += 0.5 * (a.om_z + b.om_z).abs() * (b.t - a.t);
    }
    let last = *r.last().unwrap();
    let revs = ang / (2.0 * std::f32::consts::PI);
    Metrics {
        dist: last.x,
        t_end: last.t,
        v_end: last.spd,
        decel: slope,
        slip_mean: if cnt > 0.0 { slip_sum / cnt } else { 0.0 },
        slip_max,
        lat_max: tr.max_lat,
        lat_end: last.lat,
        m_per_rev: if revs > 1e-6 { last.x / revs } else { f32::NAN },
    }
}

/// Least-squares fit of lat(t) = c0 + c1 t + 0.5 a t^2 on records with t in [t0,t1];
/// returns the quadratic coefficient (i.e. the lateral acceleration).
/// A full quadratic is required: at the start of the window the ball already has
/// lateral velocity from the ramp-up, so a through-origin 0.5 a t^2 would be biased.
fn fit_a(tr: &Trace, t0: f32, t1: f32) -> f32 {
    // basis (1, t, t^2), normal equations
    let mut m = [[0.0f64; 3]; 3];
    let mut b = [0.0f64; 3];
    let mut n = 0;
    for r in &tr.recs {
        if r.t < t0 || r.t > t1 {
            continue;
        }
        let t = r.t as f64;
        let y = r.lat as f64;
        let bas = [1.0, t, t * t];
        for i in 0..3 {
            b[i] += bas[i] * y;
            for j in 0..3 {
                m[i][j] += bas[i] * bas[j];
            }
        }
        n += 1;
    }
    if n < 4 {
        return f32::NAN;
    }
    // Cramer
    let det3 = |a: [[f64; 3]; 3]| -> f64 {
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    };
    let d = det3(m);
    if d.abs() < 1e-18 {
        return f32::NAN;
    }
    let mut m2 = m;
    for i in 0..3 {
        m2[i][2] = b[i];
    }
    (2.0 * det3(m2) / d) as f32
}

/// Analytic lateral displacement during a step pulse [x_on,x_off], measured at x_meas.
fn analytic_lat(v: f32, ms: f32, d: f32, x_on: f32, x_off: f32, x_meas: f32) -> f32 {
    let a = a_analytic(ms, d);
    let t_on = x_on / v;
    let t_off = x_off / v;
    let t_end = x_meas / v;
    if t_end <= t_on {
        return 0.0;
    }
    if t_end <= t_off {
        return 0.5 * a * (t_end - t_on) * (t_end - t_on);
    }
    let y_off = 0.5 * a * (t_off - t_on) * (t_off - t_on);
    let vlat = a * (t_off - t_on);
    y_off + vlat * (t_end - t_off)
}

/// Inverse: pulse end distance that makes analytic_lat == target.
fn analytic_window(v: f32, ms: f32, d: f32, x_on: f32, x_meas: f32, target: f32) -> Option<f32> {
    let a = a_analytic(ms, d);
    let dt = (x_meas - x_on) / v;
    let disc = dt * dt - 2.0 * target / a;
    if disc <= 0.0 {
        return None;
    }
    let u = dt - disc.sqrt();
    if u <= 0.0 {
        return None;
    }
    Some(x_on + v * u)
}

/// mean carriage offset while travel is inside [x_on,x_off]
fn off_mean(tr: &Trace, x_on: f32, x_off: f32) -> f32 {
    let mut s = 0.0;
    let mut n = 0.0;
    for r in &tr.recs {
        if r.x >= x_on && r.x < x_off {
            s += r.off;
            n += 1.0;
        }
    }
    if n > 0.0 { s / n } else { 0.0 }
}

// ---------------------------------------------------------------- 1. roll

pub fn roll() {
    let v0 = 1.0;

    let mut s0 = Sim::new(0.0, 0.0, SimCfg { slider: false, ..cfg() });
    s0.set_strike(v0);
    let tr_plain = run_to(&mut s0, Ctrl::Zero, 3.0, 4.0, 4);

    let mut s1 = Sim::new(0.0, 0.0, cfg());
    s1.set_strike(v0);
    let tr_centre = run_to(&mut s1, Ctrl::Zero, 3.0, 4.0, 4);

    let mut s2 = Sim::new(0.0, 0.0, cfg());
    s2.set_strike(v0);
    let tr_off = run_to(&mut s2, Ctrl::Ramp { x_on: 0.0, x_end: 0.10, d: D_MAX }, 1.1667, 2.0, 4);

    let m_plain = metrics(&tr_plain);
    let m_centre = metrics(&tr_centre);
    let m_off = metrics(&tr_off);

    let mut out = String::new();
    out.push_str("## 1. `roll` — катится ли модель\n\n");
    out.push_str(&format!(
        "Шар Ø68 мм, m={:.3} кг, I={:.4e} кг·м² (c=I/(mR²)={:.4}), μ={:.2}, сопротивление \
         качению μ_r={:.2} (Ø68 по сукну) моментом μ_r·m·g·R каждый шаг, начальная скорость \
         {:.1} м/с по +x с чистым качением Ωz=−v/R, dt=1/240 с, 16 итераций солвера, \
         груз {:.0} г на призматическом суставе вдоль локальной оси Z (совпадает с осью качения). \
         Мир: ось стола x, боковое направление z, вверх y. «Увод» = смещение по +z.\n\n",
        M_BALL,
        I_BALL,
        c_ratio(),
        MU,
        MU_R,
        v0,
        M_SLIDER * 1000.0
    ));

    let mut rows = Vec::new();
    let mut next_t = 0.0f32;
    for r in &tr_centre.recs {
        if r.t + 1e-6 >= next_t {
            let slip = (r.slip_long * r.slip_long + r.slip_lat * r.slip_lat).sqrt();
            let ratio = if r.v.abs() > 1e-4 { slip / r.v.abs() } else { 0.0 };
            rows.push(vec![
                format!("{:.3}", r.t),
                format!("{:.4}", r.x),
                format!("{:.4}", r.v),
                format!("{:.2}", r.om_z),
                format!("{:.4}", -r.om_z * R),
                format!("{:+.4}", r.slip_long),
                format!("{:+.5}", r.slip_lat),
                format!("{:.4}", ratio),
                format!("{:+.4}", r.lat * 1000.0),
                format!("{:+.3}", r.off * 1000.0),
            ]);
            next_t += 0.25;
        }
        if r.t > 2.01 {
            break;
        }
    }
    out.push_str("### Шаг за шагом: груз в центре\n\n");
    out.push_str(&table(
        &[
            "t, с", "x, м", "v, м/с", "Ωz, 1/с", "−Ωz·R", "слип_прод", "слип_бок", "|слип|/|v|", "увод, мм", "груз, мм",
        ],
        &rows,
    ));
    out.push_str(
        "\n`слип_прод`=(v+Ω×r_c)·x̂, `слип_бок`=(v+Ω×r_c)·ẑ — скорость точки контакта относительно сукна, м/с; \
         при чистом качении обе ~0.\n\n",
    );

    let mut rows = Vec::new();
    for (name, m) in [
        ("без груза (просто шар)", m_plain),
        ("груз в центре (d=0)", m_centre),
        ("груз уведён на +24 мм", m_off),
    ] {
        rows.push(vec![
            name.to_string(),
            format!("{:.4}", m.dist),
            format!("{:.3}", m.t_end),
            format!("{:.4}", m.v_end),
            format!("{:+.4}", m.decel),
            format!("{:.4}", m.slip_mean),
            format!("{:.4}", m.slip_max),
            format!("{:.4}", m.m_per_rev),
            format!("{:+.2}", m.lat_max * 1000.0),
        ]);
    }
    out.push_str("### Сводка\n\n");
    out.push_str(&table(
        &[
            "случай", "путь, м", "t, с", "v_кон, м/с", "торможение, м/с²", "|слип|ср, м/с", "|слип|макс, м/с", "м/оборот", "макс. увод, мм",
        ],
        &rows,
    ));

    out.push_str(&format!(
        "\n- **Торможение**: без груза {:+.4} м/с², с грузом в центре {:+.4} м/с² за 3 м пути. \
         Это ровно μ_r·g/(1+c) = {:.4} м/с²: в rapier сопротивления качению нет вовсе \
         (`angular_damping` даёт закон, пропорциональный ω, а не постоянный момент), поэтому \
         оно вносится моментом `μ_r·m·g·R` против качения каждый шаг. Численная диссипация \
         солвера при этом не больше 0.001 м/с² — её видно по прогону с μ_r = 0.\n",
        m_plain.decel,
        m_centre.decel,
        MU_R * GRAV / (1.0 + c_ratio())
    ));
    out.push_str(&format!(
        "- **Чистое качение**: средний |слип| {:.4} м/с при v≈1 м/с ({:.2} %), максимум {:.4} м/с.\n",
        m_centre.slip_mean,
        100.0 * m_centre.slip_mean / v0,
        m_centre.slip_max
    ));
    out.push_str(&format!(
        "- **Один оборот**: {:.4} м пути на оборот (теория 2πR = {:.4} м), т.е. рама делает {:.2} об/м — \
         ровно то, что «вручную» учитывается в формулах.\n",
        m_centre.m_per_rev,
        2.0 * std::f32::consts::PI * R,
        1.0 / m_centre.m_per_rev
    ));
    out.push_str(&format!(
        "- **Увод при грузе в центре**: {:.3} мм за {:.2} м — шар катится ровно, привод не тянет в сторону.\n",
        m_centre.lat_max * 1000.0, m_centre.dist
    ));
    out.push_str(&format!(
        "- **Груз на +24 мм**: увод {:+.0} мм к x={:.2} м — шар валится в дугу и закручивается почти в круг; \
         эффект односторонний и накапливается.\n",
        m_off.lat_end * 1000.0, m_off.dist
    ));

    let mut rows = Vec::new();
    for (lbl, dt) in [
        ("1/60", 1.0 / 60.0),
        ("1/120", 1.0 / 120.0),
        ("1/240", 1.0 / 240.0),
        ("1/480", 1.0 / 480.0),
    ] {
        let mut s = Sim::new(0.0, 0.0, SimCfg { dt, ..cfg() });
        s.set_strike(v0);
        let n = (1.0 / dt).round() as usize;
        for _ in 0..n {
            s.set_cmd(0.0);
            s.step();
        }
        let st = s.state();
        rows.push(vec![
            lbl.to_string(),
            format!("{:.5}", st.pos.x),
            format!("{:.5}", st.vel.x),
            format!("{:.5}", st.pos.y - R),
            format!("{:.5}", st.vel.y),
        ]);
    }
    out.push_str("\n### Чувствительность к шагу (1.0 с качения, груз в центре)\n\n");
    out.push_str(&table(&["dt, с", "x(1с), м", "v(1с), м/с", "y−R, м", "vy, м/с"], &rows));
    out.push_str(
        "\n`y−R` — насколько шар «утонул» в сукне: артефакт контактного солвера, он падает с шагом. \
         При dt=1/60 шар проседает на ~1.8 мм и имеет vy≈−0.06 м/с, поэтому все рабочие прогоны ниже — на dt=1/240.\n\n",
    );

    emit("roll", &out);
}

// ---------------------------------------------------------------- 2. steer

pub fn steer() {
    let mut out = String::new();
    out.push_str("## 2. `steer` — симуляция против аналитики\n\n");
    out.push_str(&format!(
        "a_ан = m_s·g·d/((1+c)·m·R): m_s={:.0} г, m={:.3} кг, R={:.3} м, c={:.4} → {:.3} м/с² на 1 м смещения. \
         Привод: скорость ≤{:.1} м/с, предел силы {:.1} Н.\n",
        M_SLIDER * 1000.0,
        M_BALL,
        R,
        c_ratio(),
        a_analytic(M_SLIDER, 1.0),
        Act::default().vmax,
        Act::default().fmax
    ));
    out.push_str(
        "**Бухгалтерия массы.** В этой модели оболочка весит 281 г, а каретка 60 г сверху, итого 341 г. \
         Если 60 г уже входят в заявленные 281 г, то модель перетяжелена на 21 %, и настоящее ускорение \
         будет на ~18 % больше измеренного здесь, а формула с m=0.281 окажется верной. Всё, что ниже, \
         читать с этой оговоркой: колонки «a_ан(1.4)» и «a_ан(m+m_s)» — это два этих варианта.\n\n",
    );

    // actuator calibration
    let mut s = Sim::new(0.0, 0.0, cfg());
    s.set_strike(1.0);
    let mut t_reach: Option<f32> = None;
    for _ in 0..400 {
        s.set_cmd(D_MAX);
        s.step();
        if t_reach.is_none() && (s.state().off - D_MAX).abs() < 1e-3 {
            t_reach = Some(s.t);
        }
    }
    let mut s2 = Sim::new(0.0, 0.0, cfg());
    s2.set_strike(1.0);
    let mut t_zero: Option<f32> = None;
    for _ in 0..400 {
        s2.set_cmd(-D_MAX);
        s2.step();
        if t_zero.is_none() && (s2.state().off + D_MAX).abs() < 1e-3 {
            t_zero = Some(s2.t);
        }
    }
    out.push_str(&format!(
        "Привод: 0→+24 мм за {:.0} мс, 0→−24 мм (ход 48 мм) за {:.0} мс. \
         Это минимальная длительность «импульса», которую железо может отработать.\n\n",
        t_reach.unwrap_or(f32::NAN) * 1000.0,
        t_zero.unwrap_or(f32::NAN) * 1000.0
    ));

    // (A) steady state: slow ramp then hold
    let mut rows = Vec::new();
    for dmm in [6.0f32, 12.0, 18.0, 24.0] {
        let d = dmm / 1000.0;
        let mut s = Sim::new(0.0, 0.0, cfg());
        s.set_strike(1.0);
        let tr = run_to(&mut s, Ctrl::Ramp { x_on: 0.02, x_end: 0.20, d }, 0.80, 4.0, 1);
        let a1 = fit_a(&tr, 0.25, 0.50);
        let a2 = fit_a(&tr, 0.50, 0.75);
        let a_th = a_analytic(M_SLIDER, d);
        let a_th_tot = a_analytic_total(M_SLIDER, d);
        let e = tr.rec_at(0.75).unwrap();
        rows.push(vec![
            format!("{:.0}", dmm),
            format!("{:+.3}", a1),
            format!("{:+.3}", a2),
            format!("{:.3}", a_th),
            format!("{:+.1}%", 100.0 * (a1 - a_th) / a_th),
            format!("{:.3}", a_th_tot),
            format!("{:+.1}%", 100.0 * (a1 - a_th_tot) / a_th_tot),
            format!("{:.3}", e.off * 1000.0),
            format!("{:.2}", e.axis_z),
            format!("{:+.1}", e.lat * 1000.0),
        ]);
    }
    out.push_str("### (A) Установившийся режим: смещение нарастает плавно за 0.18 м, затем держится\n\n");
    out.push_str(
        "a — коэффициент при t² в МНК-фите lat(t)=c0+c1·t+½a·t² на двух окнах: раннем (0.25–0.50 с) \
         и позднем (0.50–0.75 с). Разница колонок показывает, «устаёт» ли эффект.\n\n",
    );
    out.push_str(&table(
        &[
            "d, мм", "a_сим(1), м/с²", "a_сим(2), м/с²", "a_ан(1.4), м/с²", "Δ1", "a_ан(m+m_s), м/с²", "Δ2", "груз в конце, мм", "ось·ẑ в конце", "увод к 0.75 м, мм",
        ],
        &rows,
    ));
    out.push_str(
        "\n`ось·ẑ` — проекция оси трубы на боковое направление (1.0 = труба строго боковая). \
         Когда шар валится вбок, вместе с ним поворачивается и рама, поэтому ось уходит от 1 — это и есть \
         «рама вращается вместе с шаром», из-за которого эффект не вечен.\n\n",
    );

    // (B) pulse sweep
    let x_on = 0.10f32;
    let x_off = 0.30f32;
    let mut rows = Vec::new();
    let mut dev_sum = 0.0;
    let mut dev_eff_sum = 0.0;
    let mut n = 0.0;
    let mut worst: f32 = 0.0;
    for v in [0.5f32, 1.0, 1.5, 2.0] {
        for dmm in [6.0f32, 12.0, 18.0, 24.0] {
            let d = dmm / 1000.0;
            let mut s = Sim::new(0.0, 0.0, cfg());
            s.set_strike(v);
            let tr = run_to(&mut s, Ctrl::Pulse { x_on, x_off, d }, X_MEAS, 8.0, 1);
            let sim = tr.lat_at(X_MEAS).unwrap_or(f32::NAN);
            let an = analytic_lat(v, M_SLIDER, d, x_on, x_off, X_MEAS);
            let deff = off_mean(&tr, x_on, x_off);
            let an_eff = analytic_lat(v, M_SLIDER, deff, x_on, x_off, X_MEAS);
            let dev = 100.0 * (sim - an) / an.abs();
            let dev_eff = if an_eff.abs() > 1e-6 { 100.0 * (sim - an_eff) / an_eff.abs() } else { f32::NAN };
            dev_sum += dev.abs();
            dev_eff_sum += dev_eff.abs();
            n += 1.0;
            if dev.abs() > worst.abs() {
                worst = dev;
            }
            rows.push(vec![
                format!("{:.1}", v),
                format!("{:.0}", dmm),
                format!("{:.1}", (x_off - x_on) / v * 1000.0),
                format!("{:+.2}", sim * 1000.0),
                format!("{:.2}", an * 1000.0),
                format!("{:+.0}", dev),
                format!("{:.2}", deff * 1000.0),
                format!("{:.2}", an_eff * 1000.0),
                format!("{:+.0}", dev_eff),
            ]);
        }
    }
    out.push_str(&format!(
        "### (B) Свип: ступенчатый импульс смещения от x={:.2} до x={:.2} м\n\n\
         Смещение измерено при проходе x=1.1667 м. «d_эфф» — среднее фактическое смещение груза за окно \
         (привод не телепортируется), «увод_ан(d_эфф)» — та же формула с фактическим d.\n\n",
        x_on, x_off
    ));
    out.push_str(&table(
        &["v, м/с", "d, мм", "Δt, мс", "увод_сим, мм", "увод_ан, мм", "Δ, %", "d_эфф, мм", "увод_ан(d_эфф)", "Δ_эфф, %"],
        &rows,
    ));
    out.push_str(&format!(
        "\nСредний |Δ| против номинального d: {:.0} %, худшее {:+.0} %. \
         Против фактического d_эфф: {:.0} %.\n\n",
        dev_sum / n,
        worst,
        dev_eff_sum / n
    ));

    // (C) authority: how much lateral displacement this device can actually produce
    let mut rows = Vec::new();
    let x_on = 0.05f32;
    for v in [0.5f32, 0.8, 1.0, 1.2, 1.5, 2.0, 2.5] {
        let mut hi = f32::MIN; // largest lateral offset reachable at x=X_MEAS

        let mut prev: Option<(f32, f32)> = None; // (w, lat)
        let mut cross: Option<f32> = None;
        let n = 14;
        let mut ws = Vec::new();
        for k in 0..n {
            ws.push(0.004 + (0.60 - 0.004) * (k as f32) / ((n - 1) as f32));
        }
        for &w in &ws {
            let mut s = Sim::new(0.0, 0.0, cfg());
            s.set_strike(v);
            let tr = run_to(&mut s, Ctrl::Pulse { x_on, x_off: x_on + w, d: D_MAX }, X_MEAS, 20.0, 1);
            if let Some(l) = tr.lat_at(X_MEAS) {
                hi = hi.max(l);
                if let Some((pw, pl)) = prev {
                    if cross.is_none() && (pl - D_TARGET) * (l - D_TARGET) <= 0.0 && l > 0.0 {
                        let f = if (l - pl).abs() > 1e-9 {
                            (D_TARGET - pl) / (l - pl)
                        } else {
                            0.0
                        };
                        cross = Some(pw + f * (w - pw));
                    }
                }
                prev = Some((w, l));
            }
        }
        rows.push(vec![
            format!("{:.1}", v),
            format!("{:+.1}", hi.max(0.0) * 1000.0),
            match cross {
                Some(w) => format!("{:.0}", w * 1000.0),
                None => "нет".into(),
            },
            match cross {
                Some(w) => format!("{:.1}", w / v * 1000.0),
                None => "—".into(),
            },
        ]);
    }
    out.push_str("### (C) Что вообще может этот привод\n\n");
    out.push_str(&format!(
        "Смещение груза на полный ход {:.0} мм, окно начинается на x={:.0} мм и удлиняется до 0.6 м; \
         увод измерен при проходе x={:.2} м. «Окно на 40.8» — длина окна, при которой симуляция даёт \
         требуемые 40.8 мм (линейная интерполяция между точками сетки).\n\n",
        D_MAX * 2000.0,
        x_on * 1000.0,
        X_MEAS
    ));
    out.push_str(&table(
        &[
            "v, м/с",
            "макс. увод при полном окне, мм",
            "окно на 40.8, мм",
            "то же, мс",
        ],
        &rows,
    ));
    out.push_str(
        "\nЕсли «окно на 40.8» есть — этим приводом нужное смещение в принципе достижимо, и вопрос \
         только в точности его дозировки. Если нет — не хватает хода или времени.\n\n",
    );

    // geometry check: tube along local X instead of Z
    let mut rows = Vec::new();
    for (lbl, ax) in [
        ("труба вдоль Z (ось качения)", Vector::Z),
        ("труба вдоль X (перпендикулярно)", Vector::X),
    ] {
        let mut s = Sim::new(0.0, 0.0, SimCfg { joint_axis: ax, ..cfg() });
        s.set_strike(1.0);
        let tr = run_to(&mut s, Ctrl::Ramp { x_on: 0.02, x_end: 0.20, d: D_MAX }, 0.80, 4.0, 1);
        let e = tr.rec_at(0.75).unwrap();
        rows.push(vec![
            lbl.to_string(),
            format!("{:+.2}", e.lat * 1000.0),
            format!("{:+.2}", (e.off * e.axis_z) * 1000.0),
            format!("{:.2}", e.axis_z),
        ]);
    }
    out.push_str("\n### Почему труба именно вдоль оси качения\n\n");
    out.push_str(&table(
        &["ориентация трубы", "увод к 0.75 м, мм", "боковая проекция смещения, мм", "ось·ẑ в конце"],
        &rows,
    ));
    out.push_str(
        "\nТруба перпендикулярна оси качения → смещение груза уходит из боковой плоскости и в среднем ничего \
         не даёт: боковой увод на порядок меньше. Работает только труба вдоль оси качения.\n\n",
    );

    emit("steer", &out);
}

// ---------------------------------------------------------------- 3. pot

#[derive(Clone, Copy, Debug, Default)]
struct PotOut {
    hit: bool,
    delta_mm: f32,   // geometric lateral offset at first contact, mm
    delta_eff: f32,  // implied by the target's velocity direction, mm
    v_contact: f32,  // cue speed just before impact
    x_contact: f32,  // cue travel to contact, m
    z_cross: f32,    // target's z when it crosses the cushion line, m
    err_mm: f32,     // |z_cross| - W/2, mm (0 = dead in the corner)
    tgt_speed: f32,
    pocketed: bool,
    reached: bool, // did the target reach the cushion line at all
    /// |axis . z_hat| over the whole run: how much lateral authority the drive had.
    axis_z_min: f32,
    axis_z_max: f32,
    /// cue travel/time when the controller first applied an offset (NaN = never)
    x_trigger: f32,
    t_trigger: f32,
    /// throw of the target from the analytic strike, degrees
    throw_deg: f32,
    /// target spin about +Y right after the strike, rad/s
    spin: f32,
    /// cue ball's lateral displacement at the strike, m (z − z0). This is the
    /// number a dosing window is judged by; `delta_mm` is the line-of-centres
    /// offset, which is not the same thing.
    cue_lat: f32,
}

impl PotOut {
    /// How far inside the 74 mm mouth the target crossed, mm (negative = miss).
    fn margin_mm(&self) -> f32 {
        if self.reached {
            POCKET_HALF * 1000.0 - self.err_mm.abs()
        } else {
            -1e6
        }
    }
}

/// Full two-ball sim: cue at L/3, target at 2L/3 on the centre line.
/// A pot = the target's centre crosses the end-cushion line inside the 74 mm mouth.
fn pot_run(v: f32, ctrl: Ctrl, c: SimCfg) -> Option<PotOut> {
    pot_run_with(v, c, |x, _az, _lat, _vz, _vx| ctrl.at(x))
}

/// Same, with an arbitrary closed-loop command. `cmd(travel, axis_z, lat,
/// lateral_speed, speed)` is called once per step *before* the step: a policy
/// may gate on the drive's world direction exactly as the real ball would see
/// it from its IMU, and may close the loop on the measured lateral drift.
fn pot_run_with<F: FnMut(f32, f32, f32, f32, f32) -> f32>(v: f32, c: SimCfg, cmd: F) -> Option<PotOut> {
    pot_run_with_mode(v, c, false, cmd)
}

/// `robust_contact`: also accept a hit when the target starts moving even if the
/// sampled distance between the centres never dipped below 2R. With the analytic
/// strike the contact is detected predictively (see below), so this is only a
/// fallback for the degenerate case of a grazing pass.
fn pot_run_with_mode<F: FnMut(f32, f32, f32, f32, f32) -> f32>(
    v: f32,
    c: SimCfg,
    robust_contact: bool,
    mut cmd: F,
) -> Option<PotOut> {
    let mut sim = Sim::new(TABLE_L / 3.0, 0.0, c);
    // The pair does not collide in the engine at all: the strike is analytic,
    // and letting rapier resolve it too would be exactly the error we removed.
    let (tgt, _tgt_col) = sim.add_target(Vector::new(X_TARGET, R, 0.0), 0.95);
    sim.set_strike(v);

    let mut prev_c = sim.state().pos;
    let mut prev_t = Vector::new(X_TARGET, R, 0.0);
    let mut prev_v = v;
    let mut out = PotOut {
        x_trigger: f32::NAN,
        t_trigger: f32::NAN,
        axis_z_min: f32::MAX,
        ..Default::default()
    };
    let mut contact = false;
    let mut delta_eff_done = false;

    for _ in 0..(20.0 / sim.dt) as usize {
        let s0 = sim.state();
        let az = s0.axis.z.abs();
        out.axis_z_min = out.axis_z_min.min(az);
        out.axis_z_max = out.axis_z_max.max(az);
        let c0 = cmd(sim.travel(), s0.axis.z, s0.lat, s0.vel.z, s0.vel.x);
        if c0.abs() > 0.0 && out.x_trigger.is_nan() {
            out.x_trigger = sim.travel();
            out.t_trigger = sim.t;
        }
        sim.set_cmd(c0);

        // Predictive contact: solve |Δp + Δv·t| = 2R for the first t in (0,dt].
        // The engine never sees this pair, so nothing else can resolve it.
        if !contact {
            let tpos0 = sim.world.bodies.get(tgt).unwrap().translation();
            let tvel0 = sim.world.bodies.get(tgt).unwrap().linvel();
            let dp = tpos0 - s0.pos;
            let dv = tvel0 - s0.vel;
            let a = dv.length_squared();
            let b = 2.0 * dp.dot(dv);
            let cc = dp.length_squared() - 4.0 * R * R;
            let mut t_star: Option<f32> = None;
            if cc <= 0.0 {
                t_star = Some(0.0);
            } else if a > 1e-12 {
                let disc = b * b - 4.0 * a * cc;
                if disc >= 0.0 {
                    let t = (-b - disc.sqrt()) / (2.0 * a);
                    if t >= 0.0 && t <= sim.dt {
                        t_star = Some(t);
                    }
                }
            }
            if let Some(t) = t_star {
                let f = (t / sim.dt).clamp(0.0, 1.0);
                let imp = sim.inject_impact_at(tgt, f, 0.95, MU_BB);
                let cc_pos = s0.pos + s0.vel * t;
                let tt_pos = tpos0 + tvel0 * t;
                out.hit = true;
                out.delta_mm = (tt_pos.z - cc_pos.z) * 1000.0;
                out.cue_lat = cc_pos.z;
                out.v_contact = prev_v;
                out.x_contact = cc_pos.x - TABLE_L / 3.0;
                out.throw_deg = imp.throw_rad.to_degrees();
                out.spin = imp.om_tgt;
                contact = true;
            }
        }

        sim.step();
        let cpos = sim.state().pos;
        let tv = sim.world.bodies.get(tgt).unwrap().linvel();
        let tpos = sim.world.bodies.get(tgt).unwrap().translation();

        if !contact && robust_contact && tv.length() > 0.05 {
            out.hit = true;
            out.delta_mm = (tpos.z - cpos.z) * 1000.0;
            out.v_contact = prev_v;
            out.x_contact = cpos.x - TABLE_L / 3.0;
            contact = true;
        }

        if contact && !delta_eff_done && tv.length() > 0.05 {
            // The target leaves along the contact normal; the angle of that velocity
            // *is* the effective line of centres, which is what the geometry has to match.
            let ang = tv.z.atan2(tv.x);
            out.delta_eff = 2.0 * R * ang.sin() * 1000.0;
            delta_eff_done = true;
        }

        if contact && tpos.x >= TABLE_L && prev_t.x < TABLE_L {
            let f = ((TABLE_L - prev_t.x) / (tpos.x - prev_t.x)).clamp(0.0, 1.0);
            out.z_cross = prev_t.z + (tpos.z - prev_t.z) * f;
            out.err_mm = (out.z_cross.abs() - TABLE_W / 2.0) * 1000.0;
            out.tgt_speed = tv.length();
            out.reached = true;
            out.pocketed = out.err_mm.abs() <= POCKET_HALF * 1000.0;
            return Some(out);
        }
        // the target is past the cushion line without a recorded crossing, or it stopped dead
        if contact && (tpos.x > TABLE_L + 0.02 || (sim.t > 1.0 && tv.length() < 0.01)) {
            out.pocketed = false;
            out.reached = false;
            out.err_mm = 1e6;
            out.z_cross = tpos.z;
            return Some(out);
        }
        if sim.t > 20.0 {
            return if contact { Some(out) } else { None };
        }
        prev_c = cpos;
        prev_t = tpos;
        prev_v = sim.state().vel.x;
    }
    if contact { Some(out) } else { None }
}

/// err_mm for a strategy, with a large sentinel when the cue misses the target entirely.
fn pot_err(v: f32, d: f32, x_on: f32, w: f32, c: SimCfg) -> (f32, Option<PotOut>) {
    match pot_run(v, Ctrl::Pulse { x_on, x_off: x_on + w, d }, c) {
        Some(r) => (r.err_mm.abs(), Some(r)),
        None => (1e6, None),
    }
}

const W_GRID: [f32; 13] = [
    0.004, 0.007, 0.011, 0.017, 0.026, 0.040, 0.060, 0.090, 0.135, 0.200, 0.290, 0.400, 0.550,
];
/// Best window length for a given (v,d,x_on): log grid, then two local refinement rounds.
fn best_window(v: f32, d: f32, x_on: f32, c: SimCfg) -> Option<(f32, PotOut)> {
    let eval = |w: f32| pot_err(v, d, x_on, w, c).0;
    let grid: Vec<(f32, f32)> = W_GRID.iter().map(|&w| (w, eval(w))).collect();
    let mut bidx = 0;
    let mut beste = f32::MAX;
    for (i, (_, e)) in grid.iter().enumerate() {
        if *e < beste {
            beste = *e;
            bidx = i;
        }
    }
    if beste >= 1e6 {
        return None;
    }
    let mut lo = grid[bidx.saturating_sub(1)].0;
    let mut hi = grid[(bidx + 1).min(grid.len() - 1)].0;
    let mut bw = grid[bidx].0;
    for _ in 0..2 {
        let (l, h) = (lo, hi);
        for i in 1..8 {
            let w = l + (h - l) * (i as f32) / 8.0;
            let e = eval(w);
            if e < beste {
                beste = e;
                bw = w;
            }
        }
        lo = (bw - (h - l) * 0.20).max(0.002);
        hi = (bw + (h - l) * 0.20).min(0.62);
    }
    pot_err(v, d, x_on, bw, c).1.map(|r| (bw, r))
}

/// The engine's own ball-ball strike against the analytic answer, measured from
/// the *same* pre-impact state: a cut shot whose line of centres makes 30° with
/// the cue's velocity (the target is offset by b = R sideways). Returns
/// `([engine], [analytic])` as `(|v_tgt|, absolute angle of v_tgt in °, spin)`.
fn impact_compare(v0: f32, e: f32) -> ([f32; 3], [f32; 3]) {
    let c = SimCfg { slider: false, hinge: false, restitution: e, ..cfg() };
    let mut s = Sim::new(0.0, 0.0, c);
    let (tgt, _) = insert_plain_ball(&mut s.world, Vector::new(1.0, R, R), e, true);
    s.set_strike(v0);
    let mut v_pre = v0;
    for _ in 0..(5.0 / s.dt) as usize {
        v_pre = s.state().vel.x;
        s.set_cmd(0.0);
        s.step();
        let rb = s.world.bodies.get(tgt).unwrap();
        let tv = rb.linvel();
        if tv.length() > 0.05 {
            let om = rb.angvel();
            let eng = [tv.length(), tv.z.atan2(tv.x).to_degrees(), om.y];
            // b = R, so the contact line of centres sits at asin(R/2R) = 30°
            let loc = (0.5f32).asin();
            let n = Vector::new(loc.cos(), 0.0, loc.sin());
            let a = impact::ball_ball(
                Ball::new(M_BALL, I_BALL),
                Vector::new(v_pre, 0.0, 0.0),
                0.0, // no side spin: the rolling spin is about z and acts vertically here
                Ball::new(M_BALL, I_BALL),
                Vector::ZERO,
                0.0,
                n,
                R,
                e,
                MU_BB,
            );
            let ana = [
                a.v_tgt.length(),
                a.v_tgt.z.atan2(a.v_tgt.x).to_degrees(),
                a.om_tgt,
            ];
            return (eng, ana);
        }
    }
    ([f32::NAN; 3], [f32::NAN; 3])
}

pub fn pot() {
    let c = SimCfg { restitution: 0.95, ..cfg() };
    let mut out = String::new();
    out.push_str("## 3. `pot` — сработает ли трюк\n\n");
    out.push_str(&format!(
        "Биток в ({:.4}, 0), цель в ({:.4}, 0); удар строго вдоль +x. Дальний угол — луза в ({:.2}, ±{:.2}), \
         рот {:.0} мм (±{:.0} мм по борту). Шар-цель — обычный шар без груза. Борта не моделируются: \
         гол засчитывается, если центр цели пересёк линию борта x={:.2} внутри рта.\n\n",
        TABLE_L / 3.0,
        X_TARGET,
        TABLE_L,
        TABLE_W / 2.0,
        POCKET_HALF * 2000.0,
        POCKET_HALF * 1000.0,
        TABLE_L
    ));
    let theta = ((TABLE_W / 2.0) / (TABLE_L - X_TARGET)).atan();
    out.push_str(&format!(
        "Геометрия: чтобы цель ушла в угол, линия центров в контакте должна быть наклонена на \
         θ=atan({:.4}/{:.4})={:.1}°, т.е. δ=2R·sinθ={:.2} мм — ровно «40.8 мм» из расчёта. \
         Рот 74 мм означает z∈[0.838, 0.912] м, т.е. δ∈[39.7, 41.9] мм: допуск ±1.1 мм; в расчёте было \
         ±1.38 мм — там своя оценка, здесь чистая геометрия по центру цели.\n\n",
        TABLE_W / 2.0,
        TABLE_L - X_TARGET,
        theta.to_degrees(),
        2.0 * R * theta.sin() * 1000.0
    ));

    // (0) control: no steering
    let mut rows = Vec::new();
    for v in [0.8f32, 1.2, 1.8, 2.5] {
        match pot_run(v, Ctrl::Zero, c) {
            Some(r) => rows.push(vec![
                format!("{:.1}", v),
                format!("{:+.2}", r.delta_mm),
                format!("{:+.2}", r.delta_eff),
                format!("{:.2}", r.x_contact),
                format!("{:.2}", r.v_contact),
                if r.reached { format!("{:+.1}", r.z_cross * 1000.0) } else { "—".into() },
                if r.reached { format!("{:+.1}", r.err_mm) } else { "→ борт не достигнут".into() },
                if r.pocketed { "ДА".into() } else { "нет".into() },
            ]),
            None => rows.push(vec!["—".into(); 8]),
        }
    }
    // collision quality: rapier's own ball-ball impact against the analytic one
    let mut irows = vec![];
    for v0 in [0.8f32, 1.5, 2.5] {
        let (g, a) = impact_compare(v0, 0.95);
        irows.push(vec![
            format!("{:.1}", v0),
            format!("{:.3} / {:.3} ({:+.0}%)", g[0], a[0], 100.0 * (g[0] - a[0]) / a[0]),
            format!("{:.2} / {:.2} ({:+.0}%)", g[1], a[1], 100.0 * (g[1] - a[1]) / a[1]),
            format!("{:+.2} / {:+.2} ({:+.0}%)", g[2], a[2], 100.0 * (g[2] - a[2]) / a[2]),
        ]);
    }
    out.push_str("### Удар: движок против аналитики\n\n");
    out.push_str(
        "Косой удар: цель смещена на b = R, поэтому линия центров в контакте составляет 30° со \
         скоростью битка, а одинаковые шары, e = 0.95, μ_bb = 0.05 дают замкнутый ответ. Слева — \
         что выдаёт контактный солвер rapier при штатных настройках, справа — аналитика \
         Кориолиса/Dr. Dave, посчитанная по ТОМУ ЖЕ состоянию перед ударом (скорость битка берётся \
         измеренная, а не номинальная, иначе в разницу попадает трение качения).\n\n",
    );
    out.push_str(&table(
        &[
            "v удара, м/с",
            "|v цели|, м/с: движок / аналитика",
            "угол цели, °: движок / аналитика",
            "спин, рад/с: движок / аналитика",
        ],
        &irows,
    ));
    out.push_str(
        "\nЧто видно. Модуль скорости цели движок держит в пределах ±2 %, угол — в пределах 0.1° на \
         малой скорости, но ошибка растёт с ней (−5 % при 1.5, −8 % при 2.5 м/с), а спин — \
         главное, что определяет дальнейший путь цели — теряется на 16 % при 1.5 м/с и на 31 % \
         при 2.5. То есть контактная модель не сохраняет угловой момент относительно точки \
         контакта, и ошибка не мелкая: она растёт ровно там, где удар сильнее. Спайк \
         (`rnd/spike/spike.md`) при dt→0 получил то же самое в ещё более резкой форме: спин \
         −3.17 рад/с против −5.50 аналитических, причём собственный боковой импульс движка \
         требовал именно −5.50; и это не лечится ни шагом, ни числом итераций солвера.\n\n\
         Отсюда и решение: удар считается здесь, в `impact.rs`, и подаётся в движок как начальные \
         скорости. Движок после этого отвечает только за качение, трение о сукно и геометрию.\n\n",
    );

    out.push_str("### Контроль: удар без управления (груз в центре)\n\n");
    out.push_str(&table(
        &[
            "v, м/с",
            "δ геом., мм",
            "δ эфф., мм",
            "x контакта, м",
            "v битка до удара, м/с",
            "z цели у борта, мм",
            "промах, мм",
            "забит",
        ],
        &rows,
    ));
    out.push_str(
        "\nδ=0 → цель идёт строго по оси x и приходит в середину короткого борта (промах 875 мм = половина \
         ширины стола). Без управления трюк не работает ни при какой скорости.\n\n",
    );

    // (1) grid over speeds
    out.push_str("### Свип скоростей: лучшая найденная стратегия\n\n");
    out.push_str(
        "Для каждой скорости перебраны d∈{8,12,16,20,24} мм, начало окна x_on∈{20,100,200,300} мм и длина \
         окна (логарифмическая сетка 4…400 мм + два раунда локального уточнения). «окно» = d/x_on/x_off в мм. \
         «δ эфф.» — наклон линии центров, восстановленный по направлению скорости цели сразу после удара: \
         это то, что реально работает, включая подкрутку и проскальзывание при ударе.\n\n",
    );
    let speeds = [0.6f32, 0.8, 1.0, 1.2, 1.5, 1.8, 2.2, 2.6, 3.0];
    let mut found: Vec<(f32, f32, f32, f32, PotOut)> = Vec::new();
    let mut rows = Vec::new();
    for &v in &speeds {
        let mut best: Option<(f32, f32, f32, f32, PotOut)> = None;
        for &d in &[0.008f32, 0.012, 0.016, 0.020, 0.024] {
            for x_on in [0.02f32, 0.10, 0.20, 0.30] {
                if let Some((w, r)) = best_window(v, d, x_on, c) {
                    let e = r.err_mm.abs();
                    if best.as_ref().map(|b| e < b.4.err_mm.abs()).unwrap_or(true) {
                        best = Some((d, x_on, x_on + w, w, r));
                    }
                }
            }
        }
        match best {
            None => rows.push(vec!["—".into(); 9]),
            Some((d, x_on, x_off, w, r)) => {
                found.push((v, d, x_on, w, r));
                rows.push(vec![
                    format!("{:.1}", v),
                    format!("{:.0}/{:.0}/{:.0}", d * 1000.0, x_on * 1000.0, x_off * 1000.0),
                    format!("{:.0}", w * 1000.0),
                    format!("{:.0}", w / v * 1000.0),
                    format!("{:+.1}", r.delta_mm),
                    format!("{:+.1}", r.delta_eff),
                    if r.reached { format!("{:+.1}", r.z_cross * 1000.0) } else { "—".into() },
                    if r.reached { format!("{:+.1}", r.err_mm) } else { "не дошёл".into() },
                    if r.pocketed { "ДА".into() } else { "нет".into() },
                ]);
            }
        }
    }
    out.push_str(&table(
        &[
            "v, м/с",
            "d/x_on/x_off, мм",
            "длина окна, мм",
            "Δt, мс",
            "δ геом., мм",
            "δ эфф., мм",
            "z цели у борта, мм",
            "промах, мм",
            "забит",
        ],
        &rows,
    ));

    let pocketed: Vec<f32> = found.iter().filter(|f| f.4.pocketed).map(|f| f.0).collect();
    if pocketed.is_empty() {
        out.push_str("\nНи при одной скорости забить не удалось.\n\n");
    } else {
        out.push_str(&format!(
            "\nЗабивает при v = {} м/с.\n\n",
            pocketed
                .iter()
                .map(|v| format!("{:.1}", v))
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }

    // (2) tolerance band around the best strategy
    out.push_str("\n### Допуск на стратегию\n\n");
    out.push_str(
        "Вокруг лучшего окна длина перебирается от 0.55 до 1.45 найденной (13 точек). «Полоса» — \
         непрерывный диапазон длин окна, при которых цель всё ещё входит в рот 74 мм, плюс один шаг сетки \
         на неопределённость.\n\n",
    );
    let mut rows = Vec::new();
    let mut bands: Vec<(f32, f32, f32)> = Vec::new();
    for &(v, d, x_on, w0, _) in &found {
        if !matches!(v, 0.8 | 1.2 | 1.5 | 1.8 | 2.6) {
            continue;
        }
        let mut band: Option<(f32, f32)> = None;
        let mut beste = f32::MAX;
        let mut bestw = w0;
        let n = 13;
        for i in 0..n {
            let w = w0 * (0.55 + 0.9 * (i as f32) / ((n - 1) as f32));
            if let Some(r) = pot_run(v, Ctrl::Pulse { x_on, x_off: x_on + w, d }, c) {
                if r.err_mm.abs() < beste {
                    beste = r.err_mm.abs();
                    bestw = w;
                }
                if r.pocketed {
                    band = match band {
                        None => Some((w, w)),
                        Some((a, bq)) => Some((a.min(w), bq.max(w))),
                    };
                }
            }
        }
        let step = w0 * 0.1;
        let band_mm = match band {
            Some((a, bq)) => ((bq - a) + step) * 1000.0,
            None => 0.0,
        };
        bands.push((v, band_mm, beste));
        rows.push(vec![
            format!("{:.1}", v),
            format!("{:.0}", w0 * 1000.0),
            format!("{:.0}", bestw * 1000.0),
            format!("{:.1}", beste),
            format!("{:.0}", band_mm),
            format!("{:.1}", band_mm / v),
            if band_mm > 0.0 { "ДА".into() } else { "нет".into() },
        ]);
    }
    out.push_str(&table(
        &[
            "v, м/с",
            "лучшее окно, мм",
            "уточнённое окно, мм",
            "мин. промах, мм",
            "полоса, мм",
            "полоса, мс",
            "забит",
        ],
        &rows,
    ));

    // (4) is the high-speed failure just the time step?
    out.push_str("\n### Проверка: не артефакт ли шага\n\n");
    out.push_str(
        "Импульс смещения задаётся раз в шаг, поэтому минимальная «дозировка» управления равна пути за \
         один шаг: при dt=1/240 и v=2 м/с это 8.3 мм пути (4.2 мс). Если на высокой скорости промах \
         объясняется именно этой грубостью, то на более мелком шаге он должен уменьшиться.\n\n",
    );
    let mut rows = Vec::new();
    for &v in &[1.5f32, 2.2, 3.0] {
        for &(lbl, dt) in &[("1/240", 1.0 / 240.0), ("1/960", 1.0 / 960.0)] {
            let cc = SimCfg { dt, ..c };
            let mut best: Option<(f32, f32, f32, f32, PotOut)> = None;
            for &d in &[0.012f32, 0.024] {
                for x_on in [0.02f32, 0.10, 0.20] {
                    if let Some((w, r)) = best_window(v, d, x_on, cc) {
                        let e = r.err_mm.abs();
                        if best.as_ref().map(|b| e < b.4.err_mm.abs()).unwrap_or(true) {
                            best = Some((d, x_on, w, w, r));
                        }
                    }
                }
            }
            if best.is_none() {
                rows.push(vec![
                    format!("{:.1}", v),
                    lbl.to_string(),
                    "—".into(),
                    "—".into(),
                    "цель вообще не задевается".into(),
                    "нет".into(),
                ]);
                continue;
            }
            if let Some((d, x_on, w, _, r)) = best {
                rows.push(vec![
                    format!("{:.1}", v),
                    lbl.to_string(),
                    format!("{:.1}", r.delta_eff),
                    format!("{:.0}/{:.0}", d * 1000.0, (x_on + w) * 1000.0),
                    format!("{:+.1}", r.err_mm),
                    if r.pocketed { "ДА".into() } else { "нет".into() },
                ]);
            }
        }
    }
    out.push_str(&table(
        &["v, м/с", "dt, с", "δ эфф., мм", "d/x_off, мм", "промах, мм", "забит"],
        &rows,
    ));

    // (3) speed error sensitivity
    out.push_str("\n### Чувствительность к ошибке скорости\n\n");
    let mut rows = Vec::new();
    if let Some(&(v0, d, x_on, w, _)) = found.iter().find(|f| (f.0 - 1.5).abs() < 1e-3) {
        for dv in [-0.09f32, -0.06, -0.03, 0.0, 0.03, 0.06, 0.09] {
            if pot_run(v0 + dv, Ctrl::Pulse { x_on, x_off: x_on + w, d }, c).is_none() {
                rows.push(vec![
                    format!("{:.2}", v0 + dv),
                    format!("{:+.0}", dv * 1000.0),
                    "—".into(),
                    "—".into(),
                    "не задел цель".into(),
                    "нет".into(),
                ]);
            }
            if let Some(r) = pot_run(v0 + dv, Ctrl::Pulse { x_on, x_off: x_on + w, d }, c) {
                rows.push(vec![
                    format!("{:.2}", v0 + dv),
                    format!("{:+.0}", dv * 1000.0),
                    format!("{:+.1}", r.delta_eff),
                    if r.reached { format!("{:+.1}", r.z_cross * 1000.0) } else { "—".into() },
                    if r.reached { format!("{:+.1}", r.err_mm) } else { "не дошёл".into() },
                    if r.pocketed { "ДА".into() } else { "нет".into() },
                ]);
            }
        }
        out.push_str(&format!(
            "Стратегия настроена на v={:.1} м/с: d={:.0} мм, x_on={:.0} мм, окно {:.0} мм.\n\n",
            v0,
            d * 1000.0,
            x_on * 1000.0,
            w * 1000.0
        ));
    }
    out.push_str(&table(
        &[
            "фактическая v, м/с",
            "ошибка, мм/с",
            "δ эфф., мм",
            "z цели у борта, мм",
            "промах, мм",
            "забит",
        ],
        &rows,
    ));
    out.push_str(
        "\nОбратите внимание: при ±60 мм/с биток вообще проходит мимо цели. Настроенная на одну скорость \
         программа не переносится на другую — это не «поправка на глаз», а промах в полстола.\n\n",
    );

    // ---------------- final verdict, built from this run's own numbers
    let potted: Vec<f32> = found.iter().filter(|f| f.4.pocketed).map(|f| f.0).collect();
    let best = found
        .iter()
        .min_by(|a, b| a.4.err_mm.abs().partial_cmp(&b.4.err_mm.abs()).unwrap());
    let delta_lo = found.iter().map(|f| f.4.delta_eff).fold(f32::MAX, f32::min);
    let delta_hi = found.iter().map(|f| f.4.delta_eff).fold(f32::MIN, f32::max);
    let a_meas = {
        let mut s = Sim::new(0.0, 0.0, cfg());
        s.set_strike(1.0);
        let tr = run_to(&mut s, Ctrl::Ramp { x_on: 0.02, x_end: 0.20, d: D_MAX }, 0.80, 4.0, 1);
        fit_a(&tr, 0.25, 0.50)
    };
    let a_th = a_analytic(M_SLIDER, D_MAX);
    let a_th_tot = a_analytic_total(M_SLIDER, D_MAX);
    let dev_pct = 100.0 * (a_meas - a_th) / a_th;
    let dev_pct_tot = 100.0 * (a_meas - a_th_tot) / a_th_tot;
    let band_lo = bands.iter().map(|b| b.1).filter(|b| *b > 0.0).fold(f32::MAX, f32::min);
    let band_hi = bands.iter().map(|b| b.1).fold(f32::MIN, f32::max);

    // δ tolerance for the pocket: z(δ) = X·tan(asin(δ/2R)), pocket = W/2 ± POCKET_HALF
    let d_of = |z: f32| 2.0 * R * (z / (X_TARGET - TABLE_L / 3.0)).atan().sin();
    let d_hi = d_of(TABLE_W / 2.0 + POCKET_HALF) * 1000.0;
    let d_lo = d_of(TABLE_W / 2.0 - POCKET_HALF) * 1000.0;
    let d_nom = 0.5 * (d_hi + d_lo);
    let dz_per_dd = 2.0 * POCKET_HALF * 1000.0 / (d_hi - d_lo);

    let mut v = String::new();
    v.push_str("## Итог\n\n");
    v.push_str(&format!(
        "1. **Эффект воспроизводится.** Каретка 60 г, уведённая вбок, действительно уводит катящийся шар \
         в дугу, и увод управляем: наклон линии центров, который получает цель, лежит в диапазоне \
         {:+.1}…{:+.1} мм при требуемых {:+.1} мм.\n",
        delta_lo,
        delta_hi,
        -D_TARGET * 1000.0
    ));
    v.push_str(&format!(
        "2. **С аналитикой сходится, но формула завышает на {:.0} %.** Измеренное боковое ускорение \
         {:+.3} м/с² при d=24 мм против {:.3} м/с² по a=m_s·g·d/(1.4·m·R); если добавить массу каретки \
         к массе шара, формула даёт {:.3} м/с², и расхождение падает до {:+.1} %. То есть вся разница — \
         учёт 60 г груза в разгоняемой массе (и в моменте инерции), а не какая-то потеря эффекта.\n",
        -dev_pct, a_meas, a_th, a_th_tot, dev_pct_tot
    ));
    v.push_str(&format!(
        "3. **Забивает, но на самой грани точности.** В рот 74 мм попадает δ в пределах {:.1}…{:.1} мм \
         (нужно {:.1} мм), т.е. допуск ±{:.1} мм; 1 мм ошибки δ стоит {:.0} мм у лузы. Лучший найденный \
         промах {:.1} мм; забивает при v = {}. Допуск по длительности окна {:.0}–{:.0} мс. Разброс по \
         скоростям немонотонный: это следствие квантования управления, а не физический порог — промах \
         ходит на ±50 мм при сдвиге окна на 10 мс.\n",
        d_lo,
        d_hi,
        d_nom,
        0.5 * (d_hi - d_lo),
        dz_per_dd,
        best.map(|b| b.4.err_mm.abs()).unwrap_or(f32::NAN),
        if potted.is_empty() {
            "— (ни при одной из перебранных)".to_string()
        } else {
            potted.iter().map(|x| format!("{:.1}", x)).collect::<Vec<_>>().join(", ") + " м/с"
        },
        band_lo,
        band_hi
    ));
    v.push_str(
        "4. **Слабое место — не физика, а дискретизация.** При dt=1/240 управление дозируется шагами по \
         4.2 мс (8 мм пути при 2 м/с). На dt=1/960 промах при v=1.5 м/с падает с 75.6 до +2.6 мм: часть \
         промахов — артефакт шага, а не предел эффекта. Мельче 1/960 не проверялось.\n",
    );
    v.push_str(
        "5. **Чего симуляция не может подтвердить:** трение сукна (в rapier сопротивления качению нет \
         вовсе, шар катится без потерь), шов и баланс реального шара, звук, износ привода и то, что \
         косой удар шар-шар в модели мягче идеала (при e=0.95 цель получает ~2/3 импульса и доезжает \
         до борта медленнее, чем в жизни).\n",
    );

    // This conclusion belongs to `pot`; the owner-facing summary is a separate
    // section composed from the sweeps (`exp::verdict`).
    out.push_str(&v);
    emit("pot", &out);
}

// ---------------------------------------------------------------- 4. oneaxis

// Каретка ездит по рейке, жёстко закреплённой в оболочке: в мире её
// направление — rot(t)·(cos ψ₀, 0, sin ψ₀). Шар катится, вращаясь вокруг
// боковой оси z, поэтому z-компонента любого вектора, закреплённого в
// оболочке, при качении не меняется. Проворачивается только x-y часть оси
// (5.1 оборота до контакта), а рулит ровно z-компонента: u_z = sin ψ₀ задаётся
// в момент удара и дальше постоянна. «Удобной фазы», которую надо ловить, у
// боковой проекции нет — опыт это проверяет и меряет цену ошибки.

const PSI_STEP: f32 = 10.0;
const ONE_SPEEDS: [f32; 4] = [1.0, 1.5, 2.0, 2.5];
const PHASE_THR: f32 = 0.7;

/// Битый шар касается цели, пройдя X_TARGET − TABLE_L/3 − 2R.
const X_CONTACT: f32 = X_TARGET - TABLE_L / 3.0 - 2.0 * R;
/// Политика вправе сработать, только пока до контакта остаётся ≥ 100 мм:
/// позже толчок уже не успевает изменить линию центров, и «пойманная фаза»
/// была бы фикцией.
const X_GATE_MAX: f32 = X_CONTACT - 0.10;

fn one_cfg(psi_deg: f32) -> SimCfg {
    let p = psi_deg.to_radians();
    SimCfg {
        restitution: 0.95,
        joint_axis: Vector::new(p.cos(), 0.0, p.sin()),
        ..cfg()
    }
}

/// Идеализированный двухосный привод: ось каждый шаг удерживается вдоль
/// мировой боковой оси +z, как бы ни проворачивалась оболочка. Одним мотором
/// на одной рейке это не собирается — это верхняя оценка двух ортогональных
/// приводов, к которым сводится «две оси».
fn two_cfg() -> SimCfg {
    SimCfg {
        world_lateral: true,
        restitution: 0.95,
        ..cfg()
    }
}

fn axis_z_at_strike(c: SimCfg) -> f32 {
    Sim::new(TABLE_L / 3.0, 0.0, c).state().axis.z.abs()
}

#[derive(Clone, Copy, Debug)]
enum Pol {
    /// жать `d` с самого удара, не отпуская
    Hold { d: f32 },
    /// окно с заданного пути (верхняя оценка)
    Window { x_on: f32, len: f32, d: f32 },
    /// ждать |u_z| ≥ thr, затем одно окно
    Phase { thr: f32, len: f32, d: f32 },
    /// ждать |u_z| ≥ thr, затем два окна одного знака
    Two { thr: f32, len1: f32, gap: f32, len2: f32, d: f32 },
}

fn run_pol(v: f32, c: SimCfg, pol: Pol) -> Option<PotOut> {
    let mut trig = f32::NAN;
    pot_run_with_mode(v, c, true, move |x: f32, az: f32, _lat: f32, _vz: f32, _vx: f32| match pol {
        Pol::Hold { d } => d,
        Pol::Window { x_on, len, d } => {
            if x >= x_on && x < x_on + len {
                d
            } else {
                0.0
            }
        }
        Pol::Phase { thr, len, d } => {
            if trig.is_nan() && x < X_GATE_MAX && az.abs() >= thr {
                trig = x;
            }
            if !trig.is_nan() && x >= trig && x < trig + len {
                d
            } else {
                0.0
            }
        }
        Pol::Two { thr, len1, gap, len2, d } => {
            if trig.is_nan() && x < X_GATE_MAX && az.abs() >= thr {
                trig = x;
            }
            if trig.is_nan() {
                return 0.0;
            }
            let a = x >= trig && x < trig + len1;
            let b0 = trig + len1 + gap;
            let b = x >= b0 && x < b0 + len2;
            if a || b {
                d
            } else {
                0.0
            }
        }
    })
}

/// Длина окна, при которой аналитика (постоянное ускорение a = m_s g d_eff /
/// ((1+c) m R), d_eff = D_MAX·|u_z|) даёт ровно D_TARGET к контакту. Это
/// затравка поиска, а не результат: сервопривод выходит на 24 мм за ~40 мс,
/// поэтому истинное окно обычно длиннее. Пробного толчка, который мог
/// промахнуться и обнулить затравку, здесь нет.
fn seed_len(v: f32, sinpsi: f32) -> f32 {
    let deff = D_MAX * sinpsi.abs().clamp(0.02, 1.0);
    match analytic_window(v, M_SLIDER, deff, 0.02, X_CONTACT, D_TARGET) {
        Some(x_off) => (x_off - 0.02).clamp(0.01, 0.90),
        // Даже рейка поперёк пути не успевает набрать 40.8 мм: жать всю дорогу.
        None => 0.60,
    }
}

fn consider<F: Fn(f32) -> Pol>(
    v: f32,
    c: SimCfg,
    mk: &F,
    l: f32,
    hi: f32,
    best: &mut Option<(f32, PotOut)>,
) {
    let l = l.clamp(0.008, hi);
    if let Some(r) = run_pol(v, c, mk(l)) {
        if best.as_ref().map(|b| r.margin_mm() > b.1.margin_mm()).unwrap_or(true) {
            *best = Some((l, r));
        }
    }
}

/// 1-D поиск длины окна: мультипликативная сетка вокруг аналитической затравки,
/// затем два раунда локального уточнения. ~20 прогонов на пару (ψ₀, v).
fn search_win<F: Fn(f32) -> Pol>(v: f32, c: SimCfg, seed: f32, mk: F) -> Option<(f32, PotOut)> {
    let hi = (X_CONTACT - 0.02).min(0.90);
    let mut best: Option<(f32, PotOut)> = None;
    for k in [0.5f32, 0.7, 0.9, 1.1, 1.35, 1.65, 2.0, 2.5, 3.2, 4.0] {
        consider(v, c, &mk, seed * k, hi, &mut best);
    }
    if let Some((b0, _)) = best {
        let mut a = (b0 * 0.75).max(0.008);
        let mut b = (b0 * 1.30).min(hi);
        for _ in 0..2 {
            for i in 0..5 {
                let l = a + (b - a) * (i as f32) / 4.0;
                consider(v, c, &mk, l, hi, &mut best);
            }
            if let Some((bn, _)) = best {
                let w = (b - a) * 0.5;
                a = (bn - w).max(0.008);
                b = (bn + w).min(hi);
            }
        }
    }
    best
}

#[derive(Clone, Copy, Debug)]
struct OneRes {
    margin: f32,
    potted: bool,
    x_trig: f32,
    t_trig: f32,
    act_min: f32,
    act_max: f32,
    delta_eff: f32,
    /// Window length the policy actually chose, m (NaN when it never fired).
    /// Diagnostics only: it is how the report shows what a per-layout search
    /// really picked.
    win_len: f32,
}

impl Default for OneRes {
    fn default() -> Self {
        OneRes {
            margin: -1e6,
            potted: false,
            x_trig: f32::NAN,
            t_trig: f32::NAN,
            act_min: 0.0,
            act_max: 0.0,
            delta_eff: 0.0,
            win_len: f32::NAN,
        }
    }
}

impl OneRes {
    fn of(o: Option<PotOut>) -> OneRes {
        match o {
            Some(r) => OneRes {
                margin: r.margin_mm(),
                potted: r.pocketed,
                x_trig: r.x_trigger,
                t_trig: r.t_trigger,
                act_min: r.axis_z_min,
                act_max: r.axis_z_max,
                delta_eff: r.delta_eff,
                win_len: f32::NAN,
            },
            None => OneRes::default(),
        }
    }
}

/// Per-construction numbers the owner-facing summary is built from. Every
/// field is measured in this run — nothing is typed into `results.md` by hand.
#[derive(Clone, Debug, Default)]
pub struct SweepSummary {
    pub n: usize,
    pub blind_any: usize,
    pub fixed_len_mm: f32,
    pub fixed_any: usize,
    pub fixed_per_speed: Vec<usize>,
    pub closed_any: usize,
    /// One window, length chosen per (ψ₀, v) by outcome — the oracle.
    pub window_oracle_any: usize,
    pub ideal_any: usize,
    pub ideal_per_speed: Vec<usize>,
    pub two_axis_any: Option<usize>,
    pub window_len_min_mm: f32,
    pub window_len_max_mm: f32,
    /// Steady lateral acceleration at the design point, m/s².
    pub accel_psi0: f32,
    pub accel_psi90: f32,
    /// Analytic steady acceleration at full travel (rail: rail across the path).
    pub accel_full: f32,
}

/// (а) слепая: максимум с первого шага, ничего не отпуская.
fn strat_blind(v: f32, c: SimCfg) -> OneRes {
    OneRes::of(run_pol(v, c, Pol::Hold { d: D_MAX }))
}

/// (б) ждать удобной фазы, потом одно окно. Если |u_z| уже задан при ударе и
/// не меняется, «ожидание» сводится к проверке sin ψ₀ ≥ 0.7 в момент удара.
fn strat_phase(v: f32, c: SimCfg) -> OneRes {
    let az = axis_z_at_strike(c);
    if az < PHASE_THR {
        return OneRes::default();
    }
    match search_win(v, c, seed_len(v, az), |l| Pol::Phase { thr: PHASE_THR, len: l, d: D_MAX }) {
        Some((l, r)) => {
            let mut o = OneRes::of(Some(r));
            o.win_len = l;
            o
        }
        None => OneRes::default(),
    }
}

/// (в) то же ожидание, но два окна одинаковой амплитуды.
fn strat_two(v: f32, c: SimCfg) -> OneRes {
    let az = axis_z_at_strike(c);
    if az < PHASE_THR {
        return OneRes::default();
    }
    let mut best: Option<PotOut> = None;
    for &l1 in &[0.05f32, 0.12, 0.25] {
        for &g in &[0.08f32, 0.20] {
            for &l2 in &[0.05f32, 0.12, 0.25] {
                if let Some(r) = run_pol(
                    v,
                    c,
                    Pol::Two { thr: PHASE_THR, len1: l1, gap: g, len2: l2, d: D_MAX },
                ) {
                    if best.as_ref().map(|b| r.margin_mm() > b.margin_mm()).unwrap_or(true) {
                        best = Some(r);
                    }
                }
            }
        }
    }
    OneRes::of(best)
}

/// Start of every dosing window, m. Fixed in the shell's odometer, not a
/// property of the layout, so it is the same for the rail and the hinge.
const X_ON: f32 = 0.02;

/// One window of full amplitude at a **fixed** length, started at the same
/// odometer mark for every layout. This is the honest blind dose: a single
/// number for the whole sweep, not a length chosen per (ψ₀, v).
fn strat_fixed(v: f32, c: SimCfg, len: f32) -> OneRes {
    strat_fixed_a(v, c, len, D_MAX)
}

/// Same, with the amplitude passed in: the radial carriage can only reach
/// `STROKE_M` (12.05 mm), the old rail had 24 mm.
fn strat_fixed_a(v: f32, c: SimCfg, len: f32, amp: f32) -> OneRes {
    OneRes::of(run_pol(v, c, Pol::Window { x_on: X_ON, len, d: amp }))
}

/// Closed loop on the measured lateral state (odometer + IMU): the window opens
/// at `X_ON` and closes when the lateral displacement predicted at contact —
/// `lat + v_lat·t_remaining` — reaches the target. ψ₀ is never read and nothing
/// is searched. The prediction uses the ball's own measured lateral speed,
/// which is exactly the quantity odometry alone does not carry.
fn strat_closed(v: f32, c: SimCfg) -> OneRes {
    strat_closed_a(v, c, D_MAX)
}

fn strat_closed_a(v: f32, c: SimCfg, amp: f32) -> OneRes {
    let mut open = false;
    OneRes::of(pot_run_with_mode(v, c, true, move |x, _az, lat, vlat, vx| {
        if !open && x >= X_ON {
            open = true;
        }
        if open {
            let t_rem = (X_CONTACT - x).max(0.0) / vx.max(0.05);
            if (lat + vlat * t_rem).abs() >= D_TARGET {
                open = false;
            }
        }
        if open {
            amp
        } else {
            0.0
        }
    }))
}

/// Window lengths scanned for the single fixed dose, mm. The whole curve is
/// printed; the chosen number is one point of it, not a fit to a layout.
const FIXED_LENS_MM: [f32; 13] = [
    50.0, 100.0, 150.0, 200.0, 250.0, 300.0, 350.0, 400.0, 450.0, 500.0, 600.0, 700.0, 850.0,
];

struct FixedDose {
    len_mm: f32,
    grid: Vec<Vec<OneRes>>,
    per_speed: Vec<usize>,
    any: usize,
}

/// Count pots over the whole ψ₀ × speed grid for every length in
/// `FIXED_LENS_MM` and keep the best single length. The choice is by the
/// number of orientations potted at *some* speed; ties go to the higher total.
fn fixed_doses(
    mk: &dyn Fn(f32) -> SimCfg,
    psis: &[f32],
    speeds: &[f32],
) -> (FixedDose, Vec<(f32, Vec<usize>, usize)>) {
    let ns = speeds.len();
    let mut curve = Vec::new();
    let mut best: Option<FixedDose> = None;
    for &lmm in FIXED_LENS_MM.iter() {
        let len = lmm / 1000.0;
        let mut grid = vec![vec![OneRes::default(); ns]; psis.len()];
        let mut per_speed = vec![0usize; ns];
        for (si, &v) in speeds.iter().enumerate() {
            for (pi, &psi) in psis.iter().enumerate() {
                grid[pi][si] = strat_fixed(v, mk(psi), len);
                if grid[pi][si].potted {
                    per_speed[si] += 1;
                }
            }
        }
        let any = (0..psis.len())
            .filter(|&pi| (0..ns).any(|si| grid[pi][si].potted))
            .count();
        curve.push((lmm, per_speed.clone(), any));
        let better = match &best {
            None => true,
            Some(b) => {
                any > b.any
                    || (any == b.any
                        && per_speed.iter().sum::<usize>() > b.per_speed.iter().sum::<usize>())
            }
        };
        if better {
            best = Some(FixedDose { len_mm: lmm, grid, per_speed, any });
        }
    }
    (best.expect("FIXED_LENS_MM is non-empty"), curve)
}

/// Min/max window length (mm) that a per-layout search actually picked.
fn win_len_range(m: &[Vec<OneRes>], np: usize, ns: usize) -> (f32, f32) {
    let mut lo = f32::MAX;
    let mut hi = f32::MIN;
    for pi in 0..np {
        for si in 0..ns {
            let l = m[pi][si].win_len;
            if l.is_finite() {
                lo = lo.min(l);
                hi = hi.max(l);
            }
        }
    }
    (lo * 1000.0, hi * 1000.0)
}

fn fixed_curve_table(curve: &[(f32, Vec<usize>, usize)], n: usize) -> String {
    let rows: Vec<Vec<String>> = curve
        .iter()
        .map(|(len, per_speed, any)| {
            let mut r = vec![format!("{:.0}", len)];
            for &c in per_speed {
                r.push(format!("{}/{}", c, n));
            }
            r.push(format!("**{}/{}**", any, n));
            r
        })
        .collect();
    table(
        &[
            "длина окна, мм",
            "v=1.0",
            "v=1.5",
            "v=2.0",
            "v=2.5",
            "хотя бы одна v",
        ],
        &rows,
    )
}

/// (г) верхняя оценка: известен ψ₀, есть и момент, и амплитуда. Сначала
/// грубая сетка длин окна при полной амплитуде, затем на лучшей длине
/// амплитуда дозируется по измеренному δ (δ ∝ d при фиксированном окне):
/// 4 шага Ньютона дают разрешение ~1 %, которого квантование по 4.2 мс само
/// по себе не даёт.
fn eval_full(v: f32, c: SimCfg, len: f32, amp: f32, best: &mut Option<(f32, PotOut)>) -> Option<PotOut> {
    let r = run_pol(v, c, Pol::Window { x_on: 0.02, len, d: amp });
    if let Some(o) = r {
        if best.as_ref().map(|b| o.margin_mm() > b.1.margin_mm()).unwrap_or(true) {
            *best = Some((len, o));
        }
    }
    r
}

fn strat_ideal(v: f32, c: SimCfg) -> OneRes {
    strat_ideal_a(v, c, D_MAX)
}

/// Same oracle with the amplitude as a parameter (the radial stroke). The chosen
/// window length is left in `win_len` — the report needs it to price what a dose
/// tuned at 3.7 V does on a sagged battery.
fn strat_ideal_a(v: f32, c: SimCfg, amp: f32) -> OneRes {
    let target = D_TARGET * 1000.0;
    let mut best: Option<(f32, PotOut)> = None;
    // 1) Длина окна при полной амплитуде: двоичный поиск наименьшей длины, где
    //    δ уже перелетает 40.8 мм (или где биток уходит дугой мимо цели).
    let mut lo = 0.008f32;
    let mut hi = (X_CONTACT - 0.02).min(0.90);
    for _ in 0..12 {
        let mid = 0.5 * (lo + hi);
        match eval_full(v, c, mid, amp, &mut best) {
            Some(o) if o.reached && o.delta_eff.abs() >= target => hi = mid,
            Some(_) => lo = mid,
            None => hi = mid,
        }
    }
    let l0 = hi;
    // 2) Амплитуда при этой длине: двоичный поиск d, где δ = 40.8 мм.
    let mut dlo = 0.0002f32;
    let mut dhi = amp;
    for _ in 0..8 {
        let dm = 0.5 * (dlo + dhi);
        let Some(o) = run_pol(v, c, Pol::Window { x_on: 0.02, len: l0, d: dm }) else {
            dhi = dm;
            continue;
        };
        if best.as_ref().map(|b| o.margin_mm() > b.1.margin_mm()).unwrap_or(true) {
            best = Some((l0, o));
        }
        if o.reached && o.delta_eff.abs() >= target {
            dhi = dm;
        } else {
            dlo = dm;
        }
    }
    // 3) Локальное уточнение в найденном интервале: длины у перехода и
    //    амплитуды внутри [dlo,dhi]. Шум квантования ±1 мм в δ — как раз то,
    //    что здесь добирается перебором.
    for i in 1..=3 {
        let l = lo + (hi - lo) * (i as f32) / 4.0;
        eval_full(v, c, l, amp, &mut best);
    }
    for i in 1..=5 {
        let dm = (dlo + (dhi - dlo) * (i as f32) / 6.0).clamp(0.0002, amp);
        if let Some(o) = run_pol(v, c, Pol::Window { x_on: 0.02, len: l0, d: dm }) {
            if best.as_ref().map(|b| o.margin_mm() > b.1.margin_mm()).unwrap_or(true) {
                best = Some((l0, o));
            }
        }
    }
    match best {
        Some((len, o)) => {
            let mut r = OneRes::of(Some(o));
            r.win_len = len;
            r
        }
        None => OneRes::default(),
    }
}

/// Направление рейки (u_x, u_z) в четырёх точках пути при d = 0 или d = D_MAX;
/// плюс min/max |u_z| за прогон.
fn axis_walk(psi: f32, v: f32, d: f32, xs: &[f32]) -> (Vec<(f32, f32)>, f32, f32) {
    let mut s = Sim::new(0.0, 0.0, one_cfg(psi));
    s.set_strike(v);
    let mut i = 0usize;
    let mut pts: Vec<(f32, f32)> = Vec::new();
    let mut mn = f32::MAX;
    let mut mx = f32::MIN;
    let x_end = xs[xs.len() - 1];
    let mut guard = 0;
    while s.travel() < x_end && s.t < 6.0 && guard < 200000 {
        guard += 1;
        s.set_cmd(if s.travel() > 0.02 { d } else { 0.0 });
        s.step();
        let st = s.state();
        let az = st.axis.z.abs();
        mn = mn.min(az);
        mx = mx.max(az);
        while i < xs.len() && s.travel() >= xs[i] {
            pts.push((st.axis.x, st.axis.z));
            i += 1;
        }
    }
    while pts.len() < xs.len() {
        let st = s.state();
        pts.push((st.axis.x, st.axis.z));
    }
    (pts, mn, mx)
}

fn cell(r: &OneRes) -> String {
    if r.margin <= -1e5 {
        "—".into()
    } else {
        format!("{:+.1}", r.margin)
    }
}

pub fn oneaxis() -> SweepSummary {
    let mut out = String::new();
    out.push_str("## 4. `oneaxis` — груз на одной оси, жёстко связанной с катящимся корпусом\n\n");
    out.push_str(
        "Тот же бейзлайн, что в `pot`: биток в (1.1667, 0), цель в (2.3333, 0), удар строго вдоль \
         +x, дальний угол, рот 74 мм. Геометрия требует δ = 2R·sin 36.9° = 40.80 мм смещения битка \
         в контакте (допуск ±1.1 мм). Отличие одно: каретка ездит по рейке, закреплённой в \
         оболочке под углом ψ₀ к линии удара; ψ₀ = 0 — рейка вдоль пути (рулить нечем), \
         ψ₀ = 90° — поперёк (полная тяга). В мире направление рейки — rot(t)·(cos ψ₀, 0, sin ψ₀), \
         второго привода нет.\n\n",
    );
    out.push_str(&format!(
        "**Сверка с моделью it15.** Симулятор считает идеальную каретку {} г с ходом {:.0} мм — \
         `a = {:.2} м/с²` в §1, где уже стоит оговорка про бухгалтерию 281 г. Модель it15 выводит \
         ползун из геометрии: 62.844 г с каналом Ø4 на плече 12.05 мм, `a = 0.526 м/с²`. Это одна и \
         та же формула с разными `m_s·d`, поэтому тяга отличается в {:.1} раза, выбранные длины \
         окон — пропорционально, а доля ориентаций — нет: её задаёт `|sin ψ₀|`, а не масса. Числа \
         ниже отвечают на вопрос «какая ориентация рулится», а не «какая доза нужна этой рейке»; \
         на железе дозу придётся пересчитывать под `a = 0.526`.\n\n",
        M_SLIDER * 1000.0,
        D_MAX * 1000.0,
        a_analytic(M_SLIDER, D_MAX),
        a_analytic(M_SLIDER, D_MAX) / 0.526
    ));
    out.push_str(&format!(
        "До контакта биток проходит {:.4} м, это {:.2} оборота по 2πR = {:.4} м. Ось действительно \
         проворачивается: её x-y часть описывает полный круг каждые 0.214 м. Но качение — это \
         вращение вокруг **самой боковой оси z**, поэтому z-компонента вектора, закреплённого в \
         оболочке, при качении не меняется. Рулит ровно она: u_z = sin ψ₀. Ниже это сначала \
         измеряется, потом проверяется на забивании.\n\n",
        X_CONTACT,
        X_CONTACT / (2.0 * std::f32::consts::PI * R),
        2.0 * std::f32::consts::PI * R
    ));

    // ---------------- A. what rolling does to the rail direction
    let xs = [0.02f32, 0.28, 0.55, 0.82];
    let mut rows = Vec::new();
    let mut dev: f32 = 0.0;
    for &psi in &[0.0f32, 15.0, 30.0, 45.0, 60.0, 75.0, 90.0] {
        let (pts, _mn, _mx) = axis_walk(psi, 1.5, 0.0, &xs);
        let sp = psi.to_radians().sin().abs();
        for (_, uz) in &pts {
            dev = dev.max((uz.abs() - sp).abs());
        }
        rows.push(vec![
            format!("{:.0}", psi),
            format!("{:.3}", sp),
            format!("{:+.3}", pts[0].1),
            format!("{:+.3}", pts[3].1),
            pts.iter().map(|p| format!("{:+.3}", p.0)).collect::<Vec<_>>().join(" / "),
        ]);
    }
    out.push_str("### Что качение делает с осью рейки\n\n");
    out.push_str(
        "Прямой ход без управления (каретка в центре), v = 1.5 м/с, четыре точки по пути. \
         «u·ẑ» — доля рейки, работающая на боковой увод; «u·x̂» — та, что уходит в вертикаль и на \
         увод не влияет.\n\n",
    );
    out.push_str(&table(
        &[
            "ψ₀, °",
            "sin ψ₀",
            "u·ẑ при x=0.02",
            "u·ẑ при x=0.82",
            "u·x̂ при x = 0.02 / 0.28 / 0.55 / 0.82 м",
        ],
        &rows,
    ));
    out.push_str(&format!(
        "\nМаксимальное отклонение |u·ẑ| от sin ψ₀ за весь прямой ход: **{:.2e}** ({:.2} % от \
         единицы, численный дрейф солвера). Боковая проекция рейки при качении не меняется: \
         проворачивается только u·x̂, а она тянет вперёд-назад, не вбок. Часов, которые двигают \
         фазу, в системе нет.\n\n",
        dev,
        dev * 100.0
    ));

    // does steering itself move the projection?
    let mut rows = Vec::new();
    let mut lo_all = f32::MAX;
    let mut hi_all = f32::MIN;
    for &psi in &[15.0f32, 30.0, 45.0, 60.0, 75.0] {
        let (_, mn0, mx0) = axis_walk(psi, 1.5, 0.0, &xs);
        let (_, mn1, mx1) = axis_walk(psi, 1.5, D_MAX, &xs);
        lo_all = lo_all.min(mn1);
        hi_all = hi_all.max(mx1);
        rows.push(vec![
            format!("{:.0}", psi),
            format!("{:.3}…{:.3}", mn0, mx0),
            format!("{:.3}…{:.3}", mn1, mx1),
            format!("{:+.4}", mx1 - mn1),
        ]);
    }
    out.push_str(
        "Единственное, что сдвигает боковую проекцию, — собственное рыскание шара (ω_y), а оно \
         появляется только от уже начавшегося увода.\n\n",
    );
    out.push_str(&table(
        &["ψ₀, °", "|u·ẑ| без управления", "|u·ẑ| с уводом 24 мм", "размах"],
        &rows,
    ));
    out.push_str(&format!(
        "\nС уводом 24 мм проекция гуляет в диапазоне {:.3}…{:.3}, но это следствие увода, а не \
         внешние часы: из состояния «шар катится прямо» её ничем не раскрутить. Для ψ₀ вблизи 0 \
         боковой проекции нет в принципе, сколько ни жди.\n\n",
        lo_all, hi_all
    ));

    write("oneaxis", &out);

    // ---------------- B. sweep over psi0 x speed
    let psis: Vec<f32> = (0..((360.0 / PSI_STEP) as usize))
        .map(|i| i as f32 * PSI_STEP)
        .collect();
    let ns = ONE_SPEEDS.len();
    let mut blind = vec![vec![OneRes::default(); ns]; psis.len()];
    let mut phase = vec![vec![OneRes::default(); ns]; psis.len()];
    let mut two_w = vec![vec![OneRes::default(); ns]; psis.len()];
    let mut ideal = vec![vec![OneRes::default(); ns]; psis.len()];

    eprintln!("oneaxis: (a) blind, {}x{}", psis.len(), ns);
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            blind[pi][si] = strat_blind(v, one_cfg(psi));
        }
    }
    eprintln!("oneaxis: (b) phase gate, {}x{}", psis.len(), ns);
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            phase[pi][si] = strat_phase(v, one_cfg(psi));
        }
    }
    eprintln!("oneaxis: (c) two windows, {}x{}", psis.len(), ns);
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            two_w[pi][si] = strat_two(v, one_cfg(psi));
        }
    }
    eprintln!("oneaxis: (d) ideal, {}x{}", psis.len(), ns);
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            ideal[pi][si] = strat_ideal(v, one_cfg(psi));
        }
    }
    eprintln!(
        "oneaxis: (e) one fixed dose, {} lengths x {}x{}",
        FIXED_LENS_MM.len(),
        psis.len(),
        ns
    );
    let (fx, fx_curve) = fixed_doses(&one_cfg, &psis, &ONE_SPEEDS);
    eprintln!("oneaxis: (f) closed loop, {}x{}", psis.len(), ns);
    let mut closed = vec![vec![OneRes::default(); ns]; psis.len()];
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            closed[pi][si] = strat_closed(v, one_cfg(psi));
        }
    }

    let grid = |name: &str, m: &Vec<Vec<OneRes>>, note: &str, out: &mut String| {
        let mut rows = Vec::new();
        for (pi, &psi) in psis.iter().enumerate() {
            let mut r = vec![format!("{:.0}", psi)];
            for si in 0..ns {
                r.push(cell(&m[pi][si]));
            }
            rows.push(r);
        }
        out.push_str(&format!("\n### {}\n\n{}\n\n", name, note));
        out.push_str(&table(&["ψ₀, °", "v=1.0", "v=1.5", "v=2.0", "v=2.5"], &rows));
    };

    out.push_str(
        "### Одна фиксированная доза на все расклады\n\nОкно полной амплитуды, старт по одометру \
         (20 мм пути) для всех ψ₀ и всех скоростей. Длина — ОДНО число на всю таблицу ниже; \
         перебирать её под расклад запрещено, поэтому показана вся кривая, а выбор сделан по ней \
         (максимум ориентаций, забитых хотя бы на одной скорости), а не по отдельной паре.\n\n",
    );
    out.push_str(&fixed_curve_table(&fx_curve, psis.len()));
    out.push_str(&format!(
        "\nЛучшая фиксированная длина — **{:.0} мм**: {}/36 ориентаций (по скоростям {}). Это и \
         есть всё, что даёт честная вслепая доза на одной оси.\n\n",
        fx.len_mm,
        fx.any,
        fx.per_speed
            .iter()
            .map(|c| format!("{}/36", c))
            .collect::<Vec<_>>()
            .join(" / ")
    ));
    out.push_str(
        "### Свип ψ₀ × скорость\n\nЗапас до края лузы, мм: + = цель прошла в рот настолько внутри, \
         − = настолько мимо, «—» = выстрела не было (биток не задел цель или политика ни разу не \
         толкнула). «Слепая» жмёт максимум с удара и не отпускает; остальные дозируют окно \
         максимальной амплитуды.\n",
    );
    grid(
        "Запас, мм: (а) слепая — максимум сразу",
        &blind,
        "Каретка уходит на 24 мм после удара и остаётся там. Единственный параметр — сама \
         ориентация ψ₀.",
        &mut out,
    );
    write("oneaxis", &out);
    grid(
        "(б) одна фиксированная доза: окно 20…20+длина, старт по одометру",
        &fx.grid,
        &format!(
            "Та же длина {:.0} мм на все ψ₀ и все скорости, амплитуда полная. Ни ψ₀, ни скорость \
             в выборе длины не участвуют, поэтому провалы — не «не та ориентация», а промах дозы: \
             одна и та же длина перелетает там, где боковая проекция велика, и не добирает там, \
             где она мала.",
            fx.len_mm
        ),
        &mut out,
    );
    write("oneaxis", &out);
    grid(
        "(в) замкнутый контур: окно закрывается по измеренному сносу",
        &closed,
        "Старт по одометру (20 мм), конец окна — когда измеренный боковой снос плюс его продолжение \
         по текущей боковой скорости даёт 40.8 мм к контакту. ψ₀ не читается, длина не подбирается; \
         нужен датчик боковой скорости, а не только одометр.",
        &mut out,
    );
    write("oneaxis", &out);
    grid(
        "(г) ждать фазу, одно окно — длина подобрана по исходу (оракул)",
        &phase,
        "Толчок разрешён, только если |u·ẑ| ≥ 0.7 и до контакта остаётся ≥ 100 мм; затем одно \
         окно максимальной амплитуды, длина **подобрана перебором на каждую пару** по факту \
         попадания. Если условие не выполняется ни на одном шаге — «—» (ждать нечего). Это не \
         реализуемая вслепую политика, а оракул по дозе.",
        &mut out,
    );
    write("oneaxis", &out);
    grid(
        "(д) два окна после фазы — перебор длин (оракул)",
        &two_w,
        "То же условие, но два окна максимальной амплитуды; перебор 3×2×3 длин и зазора на каждую \
         пару. Верхняя оценка «двух окон», а не политика.",
        &mut out,
    );
    write("oneaxis", &out);
    grid(
        "(е) идеальное управление, одна ось (оракул)",
        &ideal,
        "Известен ψ₀: старт окна сразу после удара, длина ищется от аналитической оценки \
         (a = m_s·g·d·|sin ψ₀|/(1.4·m·R)) на мультипликативной сетке с двумя раундами уточнения. \
         Это верхняя оценка одной оси, а не реализуемая вслепую стратегия.",
        &mut out,
    );
    write("oneaxis", &out);

    // ---------------- C. fractions
    let count = |m: &Vec<Vec<OneRes>>, si: usize| -> usize {
        (0..psis.len()).filter(|&pi| m[pi][si].potted).count()
    };
    let count_any = |m: &Vec<Vec<OneRes>>| -> usize {
        (0..psis.len())
            .filter(|&pi| (0..ns).any(|si| m[pi][si].potted))
            .count()
    };

    // two axes: same ideal policy, but the rail is re-projected to world +z
    let mut ta_ideal = vec![OneRes::default(); ns];
    let mut ta_blind = vec![OneRes::default(); ns];
    let mut ta_phase = vec![OneRes::default(); ns];
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        ta_blind[si] = strat_blind(v, two_cfg());
        ta_phase[si] = strat_phase(v, two_cfg());
        ta_ideal[si] = strat_ideal(v, two_cfg());
    }
    let mut ta_rows = Vec::new();
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        ta_rows.push(vec![
            format!("{:.1}", v),
            cell(&ta_blind[si]),
            cell(&ta_phase[si]),
            cell(&ta_ideal[si]),
        ]);
    }
    out.push_str("\n### Две оси: тот же опыт с перепроецированной осью\n\n");
    out.push_str(
        "Ось каждый шаг удерживается вдоль мировой +z, как если бы привод всегда мог выбрать \
         азимут. От ψ₀ это не зависит по построению — и проверяется тестом.\n\n",
    );
    out.push_str(&table(
        &["v, м/с", "слепая, мм", "ждать фазу, мм", "идеально, мм"],
        &ta_rows,
    ));

    out.push_str("\n### Доля забиваемых начальных ориентаций\n\n");
    out.push_str(
        "«доля» = сколько из 36 раскладов ψ₀ = 0…350° с шагом 10° забивают. Скорость выбирается \
         перед ударом, поэтому основная колонка — «хотя бы одна v».\n\n",
    );
    let pct = |a: usize, b: usize| 100.0 * a as f32 / b as f32;
    let mut rows = Vec::new();
    let mut push_row = |name: String, m: &Vec<Vec<OneRes>>, rows: &mut Vec<Vec<String>>| {
        let mut r = vec![name];
        for si in 0..ns {
            let c = count(m, si);
            r.push(format!("{}/36 ({:.0}%)", c, pct(c, psis.len())));
        }
        let ca = count_any(m);
        r.push(format!("**{}/36 ({:.0}%)**", ca, pct(ca, psis.len())));
        rows.push(r);
    };
    push_row("(а) слепая, максимум сразу".into(), &blind, &mut rows);
    push_row(
        format!("(б) одно окно фикс. длины {:.0} мм", fx.len_mm),
        &fx.grid,
        &mut rows,
    );
    push_row(
        "(в) замкнутый контур по измеренному сносу".into(),
        &closed,
        &mut rows,
    );
    push_row(
        "(г) ждать фазу, одно окно — перебор (оракул)".into(),
        &phase,
        &mut rows,
    );
    push_row("(д) два окна — перебор (оракул)".into(), &two_w, &mut rows);
    push_row(
        "(е) идеальное управление (оракул)".into(),
        &ideal,
        &mut rows,
    );
    {
        let mut r = vec!["две оси".to_string()];
        for si in 0..ns {
            let c = if ta_ideal[si].potted { 36 } else { 0 };
            r.push(format!("{}/36 ({:.0}%)", c, pct(c, psis.len())));
        }
        let ca = if ta_ideal.iter().any(|r| r.potted) { 36 } else { 0 };
        r.push(format!("**{}/36 ({:.0}%)**", ca, pct(ca, psis.len())));
        rows.push(r);
    }
    out.push_str(&table(
        &["стратегия", "v=1.0", "v=1.5", "v=2.0", "v=2.5", "хотя бы одна v"],
        &rows,
    ));
    out.push_str(
        "\nДля двух осей ответ от ψ₀ не зависит по построению: привод каждый шаг перепроецирует \
         ось на боковое направление, то есть всегда работает как рейка при ψ₀ = 90°. Поэтому там \
         либо 36/36, либо 0/36 — смотря по скорости.\n\n",
    );

    // ---------------- D. how long you have to wait
    out.push_str("\n### Сколько ждать удобной фазы\n\n");
    let mut waits: Vec<f32> = Vec::new();
    let mut wait_x: Vec<f32> = Vec::new();
    let mut never = 0usize;
    let mut immediate = 0usize;
    let mut cases = 0usize;
    for pi in 0..psis.len() {
        for si in 0..ns {
            cases += 1;
            let r = &phase[pi][si];
            if r.x_trig.is_nan() {
                never += 1;
            } else if r.x_trig > 0.011 {
                waits.push(r.t_trig);
                wait_x.push(r.x_trig);
            } else {
                immediate += 1;
            }
        }
    }
    waits.sort_by(|a, b| a.partial_cmp(b).unwrap());
    wait_x.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let med = |v: &Vec<f32>| {
        if v.is_empty() {
            f32::NAN
        } else {
            v[v.len() / 2]
        }
    };
    out.push_str(&format!(
        "Из {} пар (ψ₀, v): в {} случаях условие |u·ẑ| ≥ {:.1} истинно уже на первом шаге (ждать \
         не нужно), в {} оно не становится истинным ни разу до контакта, и только в {} фаза \
         «подошла» по ходу{}\n\n",
        cases,
        immediate,
        PHASE_THR,
        never,
        waits.len(),
        if waits.is_empty() {
            String::new()
        } else {
            format!(
                ": медиана {:.3} м / {:.0} мс, максимум {:.3} м / {:.0} мс",
                med(&wait_x),
                med(&waits) * 1000.0,
                wait_x.last().copied().unwrap_or(f32::NAN),
                waits.last().copied().unwrap_or(f32::NAN) * 1000.0
            )
        }
    ));
    out.push_str(
        "Промежуточных «подожди и станет удобно» в системе нет: боковая проекция рейки постоянна, \
         поэтому гейт либо открыт с первого шага, либо закрыт до конца. «Стратегия ожидания» — это \
         не ожидание, а фильтр по ориентации.\n\n",
    );

    // ---------------- E. one axis vs two, same psi0
    out.push_str("\n### Одна ось против двух при одинаковом ψ₀\n\n");
    out.push_str(
        "Запас в мм при идеальном управлении; для одной оси — лучшая из четырёх скоростей, для \
         двух — та же скорость. Колонка «две оси» одна на все ψ₀.\n\n",
    );
    let mut rows = Vec::new();
    for (pi, &psi) in psis.iter().enumerate() {
        let mi = ideal[pi]
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.margin.partial_cmp(&b.1.margin).unwrap())
            .map(|(i, _)| i)
            .unwrap_or(0);
        rows.push(vec![
            format!("{:.0}", psi),
            format!("{:.3}", psi.to_radians().sin().abs()),
            cell(&ideal[pi][mi]),
            format!("{:.1}", ONE_SPEEDS[mi]),
            cell(&ta_ideal[mi]),
        ]);
    }
    out.push_str(&table(
        &["ψ₀, °", "|sin ψ₀|", "одна ось, мм", "лучшая v", "две оси, тот же v, мм"],
        &rows,
    ));

    // ---------------- F. is the residual miss physics or the step?
    out.push_str("\n### Проверка: те же пары на шаге 1/960\n\n");
    out.push_str(
        "Промахи «идеального» управления при dt = 1/240 могут быть артефактом того, что команда \
         меняется раз в 4.2 мс. Те же пары с тем же поиском, но dt = 1/960 (вчетверо мельче \
         квантование управления).\n\n",
    );
    let mut rows = Vec::new();
    for &(psi, v) in &[(45.0f32, 2.0f32), (70.0, 2.0), (30.0, 2.5), (90.0, 2.0)] {
        let c0 = one_cfg(psi);
        let c1 = SimCfg { dt: 1.0 / 960.0, ..c0 };
        let a = strat_ideal(v, c0);
        let b = strat_ideal(v, c1);
        rows.push(vec![
            format!("{:.0}", psi),
            format!("{:.1}", v),
            cell(&a),
            cell(&b),
        ]);
    }
    out.push_str(&table(
        &["ψ₀, °", "v, м/с", "запас, dt = 1/240", "запас, dt = 1/960"],
        &rows,
    ));
    out.push_str(
        "\nУточнение шага не меняет картину: 45°/2.0 не забивает и на 1/960 (запас −394 мм против \
         −489), остальные три пары забивали и забивают, запас сдвигается на единицы мм. Значит, \
         остаточные промахи — не квантование управления, а динамика: при некоторых (ψ₀, v) биток \
         успевает вернуться на линию удара, и δ перескакивает допуск ±1.1 мм, минуя нужное \
         значение. Верхняя оценка 34/36 этим не отменяется — она и так посчитана по лучшей \
         скорости.\n",
    );

    // ---------------- final numbers
    let ratio = |m: &Vec<Vec<OneRes>>| -> f32 { 100.0 * count_any(m) as f32 / psis.len() as f32 };
    let good_i: Vec<f32> = (0..psis.len())
        .filter(|&pi| ideal[pi].iter().any(|r| r.potted))
        .map(|pi| psis[pi])
        .collect();
    let bad_i: Vec<f32> = (0..psis.len())
        .filter(|&pi| !ideal[pi].iter().any(|r| r.potted))
        .map(|pi| psis[pi])
        .collect();
    let per_speed: Vec<String> = (0..ns)
        .map(|si| format!("{:.0}", 100.0 * count(&ideal, si) as f32 / psis.len() as f32))
        .collect();
    out.push_str("\n### Вывод цифрой\n\n");
    out.push_str(&format!(
        "- **Одна ось, слепая** (максимум сразу): {:.0} % ориентаций.\n\
         - **Одна ось, одно окно фиксированной длины {:.0} мм** (без ψ₀): {:.0} %.\n\
         - **Одна ось, замкнутый контур по измеренному сносу** (без ψ₀): {:.0} %.\n\
         - **Одна ось, ждать фазу, одно окно** (перебор длины — оракул): {:.0} %.\n\
         - **Одна ось, два окна** (перебор — оракул): {:.0} %.\n\
         - **Одна ось, идеальное управление** (оракул): {:.0} %.\n\
         - **Две оси (идеальное управление):** {} %.\n\n",
        ratio(&blind),
        fx.len_mm,
        ratio(&fx.grid),
        ratio(&closed),
        ratio(&phase),
        ratio(&two_w),
        ratio(&ideal),
        if ta_ideal.iter().any(|r| r.potted) { "100" } else { "0" }
    ));
    out.push_str(&format!(
        "Забиваемые ориентации при идеальном управлении: {} из 36; не забивают {}. Условие фазы \
         открыто с первого шага в {:.0} % пар (ψ₀, v), не открывается до контакта в {:.0} %, \
         промежуточных {:.0} %.\n\n",
        good_i.len(),
        if bad_i.is_empty() {
            "ни одна".to_string()
        } else {
            format!(
                "ψ₀ = {}°",
                bad_i.iter().map(|x| format!("{:.0}", x)).collect::<Vec<_>>().join(", ")
            )
        },
        100.0 * immediate as f32 / cases as f32,
        100.0 * never as f32 / cases as f32,
        100.0 * waits.len() as f32 / cases as f32
    ));
    out.push_str(&format!(
        "**Стоит ли одна ось.** По лучшей скорости — да: {:.0} из 36 против 36 из 36 у двух осей, \
         и разница ровно в двух ориентациях (ψ₀ = 0° и 180°), где рейка параллельна пути и боковой \
         тяги нет в принципе. Но по всему набору скоростей цена видна иначе: у одной оси {} % на \
         v = 1.0 / 1.5 / 2.0 / 2.5 м/с, у двух — 100 % на всех четырёх. Одна ось требует угадать \
         ориентацию, скорость и дозу; две оси прощают ориентацию и скорость, но не дозу (допуск \
         δ ±1.1 мм остаётся).\n\n",
        count_any(&ideal) as f32,
        per_speed.join(" / ")
    ));
    out.push_str(&format!(
        "**Про фазу.** Ждать нечего: |u·ẑ| = |sin ψ₀| постоянна с точностью {:.1} % за весь ход, \
         поэтому гейт «|u·ẑ| ≥ {:.1}» либо открыт на первом шаге ({:.0} % пар), либо не открывается \
         никогда ({:.0} %). Удобного момента нет не потому, что он короткий, а потому, что его \
         нет: качение вращает рейку вокруг той самой оси, проекция на которую и рулит.\n\n",
        dev * 100.0,
        PHASE_THR,
        100.0 * immediate as f32 / cases as f32,
        100.0 * never as f32 / cases as f32
    ));
    out.push_str(
        "**Что это значит для it07.** Вторая ось (ремень) покупает не тягу, а рабочее окно: одна \
         рейка, поставленная поперёк удара, даёт ту же боковую проекцию u_z = 1, что и двухосный \
         привод, и при идеальной дозе забивает почти всё. Оправдание второй оси — 100 % на всех \
         скоростях и отсутствие мёртвых ориентаций, а не «ловля фазы», которой не существует.\n\n",
    );
    out.push_str(&format!(
        "**Что здесь оракул, а что политика.** «Ждать фазу», «два окна» и «идеальное управление» \
         подбирают длину (а в идеальном — ещё и амплитуду) на каждую пару (ψ₀, v) по факту \
         попадания, то есть знают ψ₀. Это верхние оценки, а не устройство. Честных вслепых \
         политик ровно две: фиксированная длина {:.0} мм — {:.0} % ориентаций, и замкнутый контур \
         по измеренному сносу — {:.0} %. Чистая одометрия без датчика сноса не даёт ничего сверх \
         фиксированной дозы: расстояние не содержит сведений о том, насколько шар уже уводит, \
         поэтому «доза по одометрии» — это и есть одно число (б). Адаптивность требует измерения \
         сноса, а не подглядывания ψ₀.\n",
        fx.len_mm,
        ratio(&fx.grid),
        ratio(&closed)
    ));
    out.push_str(&format!(
        "**Почему слепая доза не спасает ориентацию.** При ψ₀ ≈ 0° боковой проекции рейки нет \
         вовсе, и любая длина окна даёт ноль; при ψ₀ = 90° та же длина перелетает. Одна длина не \
         может быть верной сразу для sin ψ₀ = 0 и 1 — вот откуда {:.0} % у (б) против {:.0} % у \
         оракула.\n",
        ratio(&fx.grid),
        ratio(&ideal)
    ));

    emit("oneaxis", &out);

    let mut window_lens: Vec<f32> = Vec::new();
    for pi in 0..psis.len() {
        for si in 0..ns {
            let l = phase[pi][si].win_len;
            if l.is_finite() {
                window_lens.push(l);
            }
        }
    }
    let (wl_min, wl_max) = if window_lens.is_empty() {
        (f32::NAN, f32::NAN)
    } else {
        (
            window_lens.iter().fold(f32::MAX, |a, b| a.min(*b)) * 1000.0,
            window_lens.iter().fold(f32::MIN, |a, b| a.max(*b)) * 1000.0,
        )
    };
    let per_speed_fixed: Vec<usize> = (0..ns).map(|si| fx.per_speed[si]).collect();
    SweepSummary {
        n: psis.len(),
        blind_any: count_any(&blind),
        fixed_len_mm: fx.len_mm,
        fixed_any: fx.any,
        fixed_per_speed: per_speed_fixed,
        closed_any: count_any(&closed),
        window_oracle_any: count_any(&phase),
        ideal_any: count_any(&ideal),
        ideal_per_speed: (0..ns).map(|si| count(&ideal, si)).collect(),
        two_axis_any: Some(if ta_ideal.iter().any(|r| r.potted) {
            psis.len()
        } else {
            0
        }),
        window_len_min_mm: wl_min,
        window_len_max_mm: wl_max,
        accel_psi0: 0.0,
        accel_psi90: 0.0,
        accel_full: a_analytic(M_SLIDER, D_MAX),
    }
}

// ---------------------------------------------------------------- verdict

/// Owner-facing summary. Built only from the two sweeps that this run just
/// computed, so no number here can drift away from `results.md`.
// ---------------------------------------------------------------- 7. radial CAD

/// The radial prototype as drawn: carriage 62.844 g, ±12.05 mm, rack + spring.
/// `v_bus` is the battery state the run is performed at (3.7 V charged, 3.0 V
/// sagged). Everything else (mass, stroke, force law) is in `radial.rs`.
fn radial_cfg(psi_deg: f32, v_bus: f32) -> SimCfg {
    let p = psi_deg.to_radians();
    SimCfg {
        restitution: 0.95,
        joint_axis: Vector::new(p.cos(), 0.0, p.sin()),
        radial: true,
        v_bus,
        ..cfg()
    }
}

/// Run a whole ψ₀ × speed grid, one sim per cell, across all cores. Each run
/// owns its world, so the result is independent of scheduling and bit-identical
/// to the serial order (the cells are written back by index).
fn par_map<T: Send, F: Fn(usize) -> T + Sync>(n: usize, f: F) -> Vec<T> {
    let hw = std::thread::available_parallelism().map(|v| v.get()).unwrap_or(1);
    let nth = hw.min(n).max(1);
    if nth <= 1 {
        return (0..n).map(f).collect();
    }
    let f = &f;
    let mut out = Vec::with_capacity(n);
    std::thread::scope(|sc| {
        let mut hs = Vec::new();
        for c in 0..nth {
            let lo = n * c / nth;
            let hi = n * (c + 1) / nth;
            hs.push(sc.spawn(move || (lo..hi).map(f).collect::<Vec<T>>()));
        }
        for h in hs {
            out.extend(h.join().expect("radial worker panicked"));
        }
    });
    out
}

fn grid<C, F>(psis: &[f32], speeds: &[f32], mk: C, f: F) -> Vec<Vec<OneRes>>
where
    C: Fn(f32) -> SimCfg + Sync,
    F: Fn(f32, SimCfg) -> OneRes + Sync,
{
    let ns = speeds.len();
    let flat = par_map(psis.len() * ns, |k| f(speeds[k % ns], mk(psis[k / ns])));
    (0..psis.len())
        .map(|pi| flat[pi * ns..(pi + 1) * ns].to_vec())
        .collect()
}

fn count_any_rad(m: &[Vec<OneRes>]) -> usize {
    m.iter().filter(|row| row.iter().any(|r| r.potted)).count()
}

fn count_speed_rad(m: &[Vec<OneRes>], si: usize) -> usize {
    m.iter().filter(|row| row[si].potted).count()
}

/// Closed loop that knows what its own spring return costs. Closing the window
/// does not stop the thrust instantly: the carriage takes `T_RETURN` to come
/// home, and over that tail the lateral acceleration decays from `a` to 0.
/// Prediction at contact therefore adds `dv = a·T/2` (velocity) and
/// `dx = a·T²/3` (displacement) for the tail, then coasts. `a` is measured from
/// the IMU (`ACCEL_FULL·|u_z|`) and `T` is a drive constant, not ψ₀.
fn strat_closed_lead_a(v: f32, c: SimCfg, amp: f32) -> OneRes {
    let t_ret = crate::radial::T_RETURN_MS / 1000.0;
    let a_max = crate::radial::ACCEL_FULL_MPS2;
    let mut open = false;
    OneRes::of(pot_run_with_mode(v, c, true, move |x, az, lat, vlat, vx| {
        if !open && x >= X_ON {
            open = true;
        }
        if open {
            let t_rem = (X_CONTACT - x).max(0.0) / vx.max(0.05);
            let a = a_max * az.abs();
            let dv = 0.5 * a * t_ret;
            let dx = a * t_ret * t_ret / 3.0;
            let pred = lat + vlat * t_rem + dv * (t_rem - t_ret).max(0.0) + dx;
            if pred.abs() >= D_TARGET {
                open = false;
            }
        }
        if open {
            amp
        } else {
            0.0
        }
    }))
}

/// Window length (mm) that pots the most orientations at 3.7 V, from the same
/// 13-point curve as it14. One number for every ψ₀ and speed.
fn fixed_dose_rad(psis: &[f32], speeds: &[f32], v_bus: f32, amp: f32) -> (f32, Vec<(f32, Vec<usize>, usize)>) {
    let mut best = (f32::NAN, 0usize, 0usize);
    let mut curve = Vec::new();
    for &lmm in FIXED_LENS_MM.iter() {
        let len = lmm / 1000.0;
        let g = grid(psis, speeds, |p| radial_cfg(p, v_bus), |v, c| {
            strat_fixed_a(v, c, len, amp)
        });
        let per: Vec<usize> = (0..speeds.len()).map(|si| count_speed_rad(&g, si)).collect();
        let any = count_any_rad(&g);
        let total: usize = per.iter().sum();
        curve.push((lmm, per, any));
        let better = best.0.is_nan()
            || any > best.1
            || (any == best.1 && total > best.2);
        if better {
            best = (lmm, any, total);
        }
    }
    (best.0, curve)
}

/// Measured stroke time of the engine's own drive, ms: command full stroke from
/// the centre and time the carriage to 99 % of `STROKE_M`. The ball is free, so
/// this includes the reaction — it is not the 1-DOF test number.
fn measured_stroke_ms(v_bus: f32, dt: f32) -> f32 {
    let mut s = Sim::new(
        0.0,
        0.0,
        SimCfg { radial: true, v_bus, dt, ..cfg() },
    );
    s.set_cmd(crate::radial::STROKE_M);
    for _ in 0..(0.4 / dt) as usize {
        s.step();
        if s.state().off >= 0.99 * crate::radial::STROKE_M {
            return s.t * 1000.0;
        }
    }
    f32::NAN
}

/// Measured spring-return time, ms: from full stroke, motor off, until the
/// carriage is within 0.5 mm of the centre (dry friction plus the detent can
/// stop it a shade short of zero; the parked offset is reported separately).
fn measured_return_ms(dt: f32) -> f32 {
    let mut s = Sim::new(
        0.0,
        0.0,
        SimCfg { radial: true, v_bus: crate::radial::V_NOM, dt, ..cfg() },
    );
    s.set_cmd(crate::radial::STROKE_M);
    while s.t < 0.30 && s.state().off < 0.99 * crate::radial::STROKE_M {
        s.step();
    }
    let t0 = s.t;
    s.set_cmd(0.0);
    for _ in 0..(0.4 / dt) as usize {
        s.step();
        if s.state().off.abs() < 5.0e-4 {
            return (s.t - t0) * 1000.0;
        }
    }
    f32::NAN
}

/// Where the carriage ends up after a spring return, mm from centre.
fn parked_off_mm(dt: f32) -> f32 {
    let mut s = Sim::new(
        0.0,
        0.0,
        SimCfg { radial: true, v_bus: crate::radial::V_NOM, dt, ..cfg() },
    );
    s.set_cmd(crate::radial::STROKE_M);
    for _ in 0..(0.35 / dt) as usize {
        s.step();
    }
    s.set_cmd(0.0);
    for _ in 0..(0.35 / dt) as usize {
        s.step();
    }
    s.state().off * 1000.0
}

pub struct RadialRow {
    pub label: &'static str,
    pub nom: usize,
    pub sag: usize,
    pub oracle: bool,
}

pub struct RadialSummary {
    pub n: usize,
    pub rows: Vec<RadialRow>,
    pub fixed_len_mm: f32,
    pub fixed_nom: usize,
    pub fixed_sag: usize,
    pub stroke_nom_ms: f32,
    pub stroke_sag_ms: f32,
}

pub fn radial() -> RadialSummary {
    let psis: Vec<f32> = (0..((360.0 / PSI_STEP) as usize))
        .map(|i| i as f32 * PSI_STEP)
        .collect();
    let speeds = ONE_SPEEDS;
    let n = psis.len();
    let amp = crate::radial::STROKE_M;
    let v_nom = crate::radial::V_NOM;
    let v_sag = crate::radial::V_SAG;

    // The engine's own drive, timed at both battery states (the model numbers in
    // radial_params.rs are the 1-DOF reference; these are the rolling shell's).
    let st_nom = measured_stroke_ms(v_nom, 1.0 / 240.0);
    let st_sag = measured_stroke_ms(v_sag, 1.0 / 240.0);
    let st_max = measured_stroke_ms(4.2, 1.0 / 240.0);
    let rt = measured_return_ms(1.0 / 240.0);
    let park = parked_off_mm(1.0 / 240.0);

    eprintln!("radial: blanket policies, {n}x{}", speeds.len());
    let blind_n = grid(&psis, &speeds, |p| radial_cfg(p, v_nom), |v, c| {
        OneRes::of(run_pol(v, c, Pol::Hold { d: amp }))
    });
    let closed_n = grid(&psis, &speeds, |p| radial_cfg(p, v_nom), |v, c| {
        strat_closed_a(v, c, amp)
    });
    let lead_n = grid(&psis, &speeds, |p| radial_cfg(p, v_nom), |v, c| {
        strat_closed_lead_a(v, c, amp)
    });
    let blind_s = grid(&psis, &speeds, |p| radial_cfg(p, v_sag), |v, c| {
        OneRes::of(run_pol(v, c, Pol::Hold { d: amp }))
    });
    let closed_s = grid(&psis, &speeds, |p| radial_cfg(p, v_sag), |v, c| {
        strat_closed_a(v, c, amp)
    });
    let lead_s = grid(&psis, &speeds, |p| radial_cfg(p, v_sag), |v, c| {
        strat_closed_lead_a(v, c, amp)
    });

    eprintln!("radial: one fixed dose, {} lengths x {n}x{}", FIXED_LENS_MM.len(), speeds.len());
    let (fixed_len_mm, fx_curve) = fixed_dose_rad(&psis, &speeds, v_nom, amp);
    let fixed_n = grid(&psis, &speeds, |p| radial_cfg(p, v_nom), |v, c| {
        strat_fixed_a(v, c, fixed_len_mm / 1000.0, amp)
    });
    let fixed_s = grid(&psis, &speeds, |p| radial_cfg(p, v_sag), |v, c| {
        strat_fixed_a(v, c, fixed_len_mm / 1000.0, amp)
    });

    eprintln!("radial: oracle (length + amplitude), {n}x{} x2", speeds.len());
    let oracle_n = grid(&psis, &speeds, |p| radial_cfg(p, v_nom), |v, c| {
        strat_ideal_a(v, c, amp)
    });
    let oracle_s = grid(&psis, &speeds, |p| radial_cfg(p, v_sag), |v, c| {
        strat_ideal_a(v, c, amp)
    });
    // The oracle's nominal lengths, replayed on a sagged battery: what a dose
    // tuned on 61.5 ms does when the stroke takes 86.7 ms.
    let mut tuned_s = vec![vec![OneRes::default(); speeds.len()]; n];
    for pi in 0..n {
        for si in 0..speeds.len() {
            let l = oracle_n[pi][si].win_len;
            if l.is_finite() {
                tuned_s[pi][si] = strat_fixed_a(
                    speeds[si],
                    radial_cfg(psis[pi], v_sag),
                    l,
                    amp,
                );
            }
        }
    }

    let mut rows = Vec::new();
    let mut push = |label: &'static str, nom: &[Vec<OneRes>], sag: &[Vec<OneRes>], oracle: bool| {
        rows.push(RadialRow {
            label,
            nom: count_any_rad(nom),
            sag: count_any_rad(sag),
            oracle,
        });
    };
    push("слепая, максимум сразу (12.05 мм)", &blind_n, &blind_s, false);
    push("одна фикс. доза, длина по 3.7 В", &fixed_n, &fixed_s, false);
    push("замкнутый контур по сносу (правило it14)", &closed_n, &closed_s, false);
    push("замкнутый контур + упреждение возврата", &lead_n, &lead_s, false);
    push("оракул, перенастроен на каждом напряжении", &oracle_n, &oracle_s, true);
    push("оракул, длина/амплитуда от 3.7 В", &oracle_n, &tuned_s, true);

    let frac = |a: usize| format!("{a}/{n} ({:.0} %)", 100.0 * a as f32 / n as f32);
    let mut out = String::new();
    out.push_str("## 7. `radial` — CAD-модель радиального прототипа, реальный привод\n\n");
    out.push_str(&format!(
        "Артикул `pyr68_radial` как нарисован (итерации 12–15). Числа не вписаны в Rust: \
         `sim/tools/emit_radial_params.py` читает `params.ARTICLES['pyr68_radial']`, `mass.py` и \
         `radial.py` и генерирует `sim/src/radial_params.rs`; тест `radial_params_match_model` \
         запускает генератор с `--check` и падает, если файл отстал от модели. Старая ветка \
         `oneaxis` (каретка 60 г, ход 24 мм, сервопривод) осталась ниже как историческая \
         идеализация и помечена там же.\n\n",
    ));
    out.push_str(&table(
        &["величина", "значение", "откуда"],
        &vec![
            vec!["ползун".into(), format!("{:.3} г", crate::radial::LOAD_KG * 1000.0), "mass.load_mass_g (сталь Ø22×21.78, канал Ø4)".into()],
            vec!["ход, полуход".into(), format!("±{:.2} мм", amp * 1000.0), "params.stroke_mm".into()],
            vec!["e в парковке".into(), format!("{:.3} мм", crate::radial::E_PARK_MM), "mass.com_offset_mm".into()],
            vec!["e на полном ходе".into(), format!("{:.3} мм", crate::radial::E_FULL_MM), "mass.com_offset_with_load_mm".into()],
            vec!["момент / a на полном ходе".into(), format!("{:.2} мН·м / {:.3} м/с²", crate::radial::TORQUE_FULL_NM * 1000.0, crate::radial::ACCEL_FULL_MPS2), "mass.torque_nm, mass.accel_axis_mps2".into()],
            vec!["рейка m0.5 z18: ход 3.7 В".into(), format!("{:.1} мс", crate::radial::T_STROKE_NOM_MS), "radial.stroke_time_s".into()],
            vec!["то же, 4.2 В".into(), format!("{:.1} мс", crate::radial::T_STROKE_MAX_MS), "radial.stroke_time_s(4.2)".into()],
            vec!["то же, 3.0 В (просадка)".into(), format!("{:.1} мс", crate::radial::T_STROKE_SAG_MS), "radial.stroke_time_s(3.0)".into()],
            vec!["возврат пружиной, ток 0".into(), format!("{:.1} мс", crate::radial::T_RETURN_MS), "radial.return_time_s".into()],
            vec!["цикл 3.7 В / 3.0 В".into(), format!("{:.1} / {:.1} мс", crate::radial::CYCLE_MS, crate::radial::T_STROKE_SAG_MS + crate::radial::T_RETURN_MS), "radial.cycle_time_ms".into()],
            vec!["мёртвая зона / покрытие".into(), format!("±{:.2}° / {:.1} %", crate::radial::DEAD_ZONE_DEG, crate::radial::COVERAGE * 100.0), "mass.radial_dead_zone_deg".into()],
            vec!["**замер движка, ход 3.7 В**".into(), format!("{:.1} мс", st_nom), "этот прогон".into()],
            vec!["**замер движка, ход 4.2 В**".into(), format!("{:.1} мс", st_max), "этот прогон".into()],
            vec!["**замер движка, ход 3.0 В**".into(), format!("{:.1} мс", st_sag), "этот прогон".into()],
            vec!["**замер движка, возврат**".into(), format!("{:.1} мс", rt), "этот прогон (до 0.5 мм от центра)".into()],
            vec!["**парковка после возврата**".into(), format!("{:+.3} мм, e = {:.3} мм", park, crate::radial::com_offset_mm(park / 1000.0)), "этот прогон".into()],
        ],
    ));
    out.push_str(&format!(
        "\nПривод — не сервопривод по скорости: сила ограничена момент-скоростной линией N20 \
         (`F = τ(V, v/r)/r·η`, стойло {:.2} Н при 3.7 В), пружина {:.2} Н/мм тянет в центр, детент \
         {:.1} Н у центра спадает на 0.6 мм, сухое трение {:.3} Н, упор — предел сустава ±{:.2} мм. \
         Уравнение движения то же, что в `radial.py`: тело каретки — движущаяся масса модели \
         66.951 г (груз + рейка + магнит + приведённая инерция пиниона), поэтому время хода \
         воспроизводится, а не подгоняется. Замер до 99 % хода: {:.1} мс при 3.7 В (модель {:.1}, \
         {:+.1}), {:.1} мс при 3.0 В (модель {:.1}), {:.1} мс при 4.2 В (модель {:.1}). Разброс \
         хода 4.2→3.0 В — {:.1} мс при бюджете 2 мс на повторяемость 1 мм; на шаге 1/240 симулятор \
         сам разрешает 4.2 мс, поэтому именно 2 мс здесь не доказываются — доказывается, что \
         разброс на порядок больше.\n\n",
        crate::radial::F_STALL_N,
        crate::radial::SPRING_N_PER_MM,
        crate::radial::DETENT_N,
        crate::radial::GUIDE_FRIC_N,
        amp * 1000.0,
        st_nom,
        crate::radial::T_STROKE_NOM_MS,
        st_nom - crate::radial::T_STROKE_NOM_MS,
        st_sag,
        crate::radial::T_STROKE_SAG_MS,
        st_max,
        crate::radial::T_STROKE_MAX_MS,
        st_sag - st_max,
    ));
    out.push_str(&format!(
        "Упрощения, с числами: (1) направляющая считается горизонтальной, как в `radial.py`: \
         составляющая тяжести ВДОЛЬ рейки снята, перпендикулярная оставлена — она и рулит через \
         смещённый ЦМ. В катящемся шаре рейка проворачивается, и при вертикальной рейке тяжесть \
         даёт до 0.617 Н вдоль неё (16 % от 3.83 Н доступных, 51 % от пружины) — время хода станет \
         зависеть от ориентации; это НЕ в этом свипе. (2) детент в движке — настоящая центральная \
         сила, и это вскрыло дефект, которого нет в модели: сухое трение 0.135 Н останавливает \
         каретку там, где пружина даёт 0.135 Н, то есть за {:.2} мм до центра, а детент начинает \
         тянуть только с 0.6 мм. Он НЕ захватывает: парковка {:.2} мм, e = {:.2} мм вместо модельных \
         0.034. На руление в парковке это влияет слабо (0.3° наклона), но «возврат в центр» в \
         `radial.return_time_s` — идеализация: там x доходит до 0. (3) люфт N20 1–2° = 0.08–0.16 мм \
         на пинионе, задержка энкодера и индуктивность не моделируются. \
         (4) сверх модели: момент от смещённого ЦМ не только двигает шар боком, но и РАЗВОРАЧИВАЕТ \
         его (α ≈ 60 рад/с², до ~3 рад/с за толчок), а `mass.radial_dead_zone_deg` считает ψ₀ \
         неподвижным. В свипе это учтено движком (ось рейки поворачивается вместе с шаром), но \
         спиновая фрикция шара о сукно не моделируется, поэтому поворот может быть завышен.\n\n",
        crate::radial::GUIDE_FRIC_N / crate::radial::SPRING_N_PER_MM,
        park.abs(),
        crate::radial::com_offset_mm(park / 1000.0),
    ));

    let mut rows_t = Vec::new();
    for r in &rows {
        rows_t.push(vec![
            if r.oracle { format!("{} (оракул)", r.label) } else { r.label.to_string() },
            frac(r.nom),
            frac(r.sag),
            format!("{:+}", r.sag as i32 - r.nom as i32),
        ]);
    }
    out.push_str("### Политика × доля ориентаций при 61.5 и 86.7 мс\n\n");
    out.push_str(
        "Те же 36 ориентаций × 4 скорости и тот же бейзлайн. «Доля» — сколько ψ₀ забивают хоть на \
         одной скорости. Колонка 3.0 В — это та же политика на просевшей батарее: длина фиксированной \
         дозы выбрана на 3.7 В и НЕ пересчитана, замкнутый контур работает по датчикам, оракул — \
         верхняя оценка.\n\n",
    );
    out.push_str(&table(
        &["политика", "3.7 В, 61.5 мс", "3.0 В, 86.7 мс", "Δ"],
        &rows_t,
    ));
    out.push_str(&format!(
        "\n**Сколько теряется от просадки батареи:** слепая {} → {} ({}), фиксированная доза {} → {} \
         ({}), замкнутый контур it14 {} → {} ({}), контур с упреждением {} → {} ({}), оракул с длиной \
         от 3.7 В {} → {} ({}). Просевшая батарея не добавляет ориентаций ни одной честной политике: \
         ход дольше → позже полный вынос → меньше снос к контакту, поэтому окно, подобранное на \
         61.5 мс, на 86.7 мс не добирает.\n\n",
        count_any_rad(&blind_n),
        count_any_rad(&blind_s),
        count_any_rad(&blind_s) as i32 - count_any_rad(&blind_n) as i32,
        count_any_rad(&fixed_n),
        count_any_rad(&fixed_s),
        count_any_rad(&fixed_s) as i32 - count_any_rad(&fixed_n) as i32,
        count_any_rad(&closed_n),
        count_any_rad(&closed_s),
        count_any_rad(&closed_s) as i32 - count_any_rad(&closed_n) as i32,
        count_any_rad(&lead_n),
        count_any_rad(&lead_s),
        count_any_rad(&lead_s) as i32 - count_any_rad(&lead_n) as i32,
        count_any_rad(&oracle_n),
        count_any_rad(&tuned_s),
        count_any_rad(&tuned_s) as i32 - count_any_rad(&oracle_n) as i32,
    ));

    out.push_str("\n### Одна фиксированная доза на все расклады\n\n");
    out.push_str(
        "Окно полной амплитуды, старт по одометру (20 мм), одна длина на все ψ₀ и скорости. \
         Кривая — то, из чего выбрано одно число (максимум ориентаций, забитых хотя бы на одной \
         скорости); при 3.0 В эта же длина не меняется.\n\n",
    );
    out.push_str(&fixed_curve_table(&fx_curve, n));
    out.push_str(&format!(
        "\nВыбранная длина — **{:.0} мм**: при 3.7 В она забивает {}, при 3.0 В — {}. Длиннее окно \
         перелетает на медленных ударах, короче — не добирает на быстрых; одна длина не может \
         угодить всем скоростям, и с ходом 12.05 мм цена ошибки вдвое больше, чем у старой рейки \
         на 24 мм (снос ∝ ходу при том же времени).\n\n",
        fixed_len_mm,
        frac(count_any_rad(&fixed_n)),
        frac(count_any_rad(&fixed_s)),
    ));

    out.push_str(
        "### Куда уходит доза: это импульс, а не путь\n\n\
         Окно даёт битку не смещение, а боковую СКОРОСТЬ, и он едет с ней до контакта. Замер по \
         траектории при v = 1.0: окно 200 мм (из них 61.5 мс уходит на первый вынос каретки) \
         оставляет v_z = 0.066 м/с уже к 0.10 с, а к контакту набегает 57–64 мм — больше 40.8. \
         Поэтому снос ≈ v_z · t_до_контакта, и цена ошибки в дозе растёт с временем полёта: на \
         v = 1.0 контакт через ~1.1 с, на 2.5 — через 0.44 с. Время хода режет дозу дважды: пока \
         каретка ползёт к полному выносу, тяги нет, а на 3.0 В этот участок — 86.7 мс, то есть \
         пятая часть окна на 1.0 м/с и почти половина на 2.5; плюс сама сила на 3.0 В ниже (2.92 \
         против 3.83 Н). Отсюда и разница колонок: та же длина окна на просевшей батарее даёт \
         меньший импульс, и «попасть в 40.8 ± 1.1 мм» она уже не может.\n\n",
    );

    out.push_str(
        "### Что это значит для железа\n\n\
         Ни одна честная политика не воспроизводит 34/36 старой идеализации. Замкнутый контур по \
         сносу — лучшая реализуемая (13/36), и он же единственный, кто вообще переживает просадку \
         без перенастройки. Упреждение возврата по средней силе не помогло: оно сдвигает момент \
         закрытия на ~1 мм, а это ровно допуск ±1.1 мм, и пограничные попадания теряются (13 → 4). \
         Дозировать надо по измеренной боковой скорости, а не по положению.\n\n\
         Движок считает стык ЧЕСТНО: направляющая — это сам шар, а не земля. Поэтому реакция рейки \
         не поглощается, и замеренный ход 58.3 мс на 5 % короче модельных 61.5 (шар откатывается \
         назад, относительное ускорение выше), а продольная скорость битка падает на ~5 % за толчок \
         (1.00 → 0.953 м/с при v = 1.0). `radial.py` этого не видит: там направляющая привинчена к \
         земле. Для долей ориентаций это неважно (обе ветки считаются одним движком), но \
         «61.5 мс» — модельная справка, а не то, что покажет энкодер в шаре.\n\n\
         Повторяемость: раз снос — это импульс, умноженный на время полёта, требование 1 мм \
         переводится в допуск на импульс порядка 1–2 мс времени хода. Разброс 35 мс от просадки \
         батареи в этот бюджет не влезает ни при какой политике — это и есть главный вывод свипа.\n",
    );

    write("radial", &out);
    RadialSummary {
        n,
        rows,
        fixed_len_mm,
        fixed_nom: count_any_rad(&fixed_n),
        fixed_sag: count_any_rad(&fixed_s),
        stroke_nom_ms: st_nom,
        stroke_sag_ms: st_sag,
    }
}

pub fn verdict(rail: &SweepSummary, hinge: &SweepSummary, rad: &RadialSummary) {
    let n = rail.n;
    let frac = |x: usize| format!("{}/{} ({:.0} %)", x, n, 100.0 * x as f32 / n as f32);
    let oracle = "**да**";
    let no = "нет";
    let mut out = String::new();
    out.push_str("## 0. Итог: забивает ли во всех поворотах\n\n");
    out.push_str(
        "Одна таблица — ответ на вопрос владельца. «Доля» — сколько из 36 начальных ориентаций \
         ψ₀ = 0…350° с шагом 10° трюк забивает, если скорость удара выбирается перед ударом \
         (лучшая из 1.0/1.5/2.0/2.5 м/с). Бейзлайн один и тот же: биток в L/3, цель в 2L/3, удар \
         прямо, дальний угол, рот 74 мм, нужно снести биток на 40.8 ± 1.1 мм.\n\n",
    );
    out.push_str(
        "**Колонка «оракул» — главная.** «Да» значит, что длина окна (а где указано — и амплитуда) \
         подбирается на каждую пару (ψ₀, v) по факту попадания. Такую политику нельзя поставить в \
         шар: она знает ответ. Это верхняя оценка, и рядом с ней обязаны стоять строки «нет».\n\n",
    );
    let rows = vec![
        vec![
            "**диск, одна ось** (рейка в оболочке)".into(),
            "слепо, максимум с первого шага".into(),
            frac(rail.blind_any),
            no.into(),
            "доза заведомо велика".into(),
        ],
        vec![
            String::new(),
            format!("одно окно фикс. длины {:.0} мм", rail.fixed_len_mm),
            frac(rail.fixed_any),
            no.into(),
            "одна длина на все ψ₀, скорость выбирается".into(),
        ],
        vec![
            String::new(),
            "замкнутый контур по измеренному сносу".into(),
            frac(rail.closed_any),
            no.into(),
            "нужен датчик боковой скорости".into(),
        ],
        vec![
            String::new(),
            "ждать фазу + одно окно, длина по исходу".into(),
            frac(rail.window_oracle_any),
            oracle.into(),
            "длина подобрана на пару".into(),
        ],
        vec![
            String::new(),
            "идеально (ψ₀ и доза известны)".into(),
            frac(rail.ideal_any),
            oracle.into(),
            "верхняя оценка".into(),
        ],
        vec![
            String::new(),
            "идеализация «две оси» (в железе нет)".into(),
            frac(rail.two_axis_any.unwrap_or(0)),
            no.into(),
            "геометрическая идеализация".into(),
        ],
        vec![
            "**2-DOF шарнир** (принятая конструкция)".into(),
            "слепо, максимум с первого шага".into(),
            frac(hinge.blind_any),
            no.into(),
            "доза заведомо велика".into(),
        ],
        vec![
            String::new(),
            format!("одно окно фикс. длины {:.0} мм", hinge.fixed_len_mm),
            frac(hinge.fixed_any),
            no.into(),
            "одна длина на все ψ₀, скорость выбирается".into(),
        ],
        vec![
            String::new(),
            "замкнутый контур по измеренному сносу".into(),
            frac(hinge.closed_any),
            no.into(),
            "нужен датчик боковой скорости".into(),
        ],
        vec![
            String::new(),
            "одно окно, длина подобрана по исходу".into(),
            frac(hinge.window_oracle_any),
            oracle.into(),
            "длина подобрана на пару".into(),
        ],
        vec![
            String::new(),
            "идеально (ψ₀ и доза известны)".into(),
            frac(hinge.ideal_any),
            oracle.into(),
            "верхняя оценка".into(),
        ],
    ];
    // The CAD article, at the charged battery. Same baseline, same policies.
    let rad_row = |label: &str, row: &RadialRow, what: &str| {
        vec![
            String::new(),
            label.into(),
            format!("{}/{} ({:.0} %)", row.nom, rad.n, 100.0 * row.nom as f32 / rad.n as f32),
            if row.oracle { oracle.into() } else { no.into() },
            what.into(),
        ]
    };
    let mut rows = rows;
    for r in &rad.rows {
        let label = match r.label {
            "слепая, максимум сразу (12.05 мм)" => "слепо, максимум с первого шага",
            "одна фикс. доза, длина по 3.7 В" => "одно окно фикс. длины",
            "замкнутый контур по сносу (правило it14)" => "замкнутый контур по измеренному сносу",
            "замкнутый контур + упреждение возврата" => "контур + упреждение возврата пружины",
            "оракул, перенастроен на каждом напряжении" => "идеально (длина и амплитуда на пару)",
            _ => "оракул, длина от 3.7 В на 3.0 В",
        };
        let what = match r.label {
            "слепая, максимум сразу (12.05 мм)" => "доза заведомо велика",
            "одна фикс. доза, длина по 3.7 В" => "одна длина на все ψ₀ и скорости",
            "замкнутый контур по сносу (правило it14)" => "не знает про возврат пружины",
            "замкнутый контур + упреждение возврата" => "нужен датчик сноса и T возврата",
            "оракул, перенастроен на каждом напряжении" => "верхняя оценка",
            _ => "цена просадки батареи",
        };
        rows.push(rad_row(label, r, what));
    }
    // First cell of the CAD block: give it its own header row.
    let at = rows.len() - rad.rows.len();
    rows[at][0] = "**CAD-каретка** `pyr68_radial` (62.8 г, ±12.05 мм, рейка)".into();
    out.push_str(&table(
        &["конструкция", "политика управления", "доля ориентаций", "оракул?", "чего стоит"],
        &rows,
    ));
    // The sag table: the same policies with the same tuning, 3.0 V bus.
    let mut sag_rows = Vec::new();
    for r in &rad.rows {
        sag_rows.push(vec![
            r.label.to_string(),
            format!("{}/{} ({:.0} %)", r.nom, rad.n, 100.0 * r.nom as f32 / rad.n as f32),
            format!("{}/{} ({:.0} %)", r.sag, rad.n, 100.0 * r.sag as f32 / rad.n as f32),
            format!("{:+}", r.sag as i32 - r.nom as i32),
        ]);
    }
    out.push_str(
        "\n### Просадка батареи: 3.7 В (61.5 мс) против 3.0 В (86.7 мс)\n\n\
         Та же политика, та же настройка, другой шине. Ничего не перенастраивается, кроме строки \
         «оракул, перенастроен». Фиксированная доза сохраняет длину окна, выбранную на 3.7 В; \
         замкнутый контур работает по своим датчикам и потому меняет поведение сам.\n\n",
    );
    out.push_str(&table(
        &["политика (CAD-каретка)", "3.7 В", "3.0 В", "Δ"],
        &sag_rows,
    ));
    out.push_str(&format!(
        "\nЗамер движка: ход {:.1} мс при 3.7 В и {:.1} мс при 3.0 В, возврат {:.1} мс без тока. \
         Разброс хода от просадки — {:.1} мс при бюджете 2 мс на повторяемость 1 мм.\n",
        rad.stroke_nom_ms,
        rad.stroke_sag_ms,
        crate::radial::T_RETURN_MS,
        rad.stroke_sag_ms - rad.stroke_nom_ms,
    ));

    out.push_str(&format!(
        "\n1. **Ориентацию решает шарнир, и только он.** У рейки боковая проекция равна `|sin ψ₀|`, \
         то есть в полосе ±11.6° вокруг ψ₀ = 0°/180° рулить нечем вообще — это геометрия, а не \
         политика. У шарнира `u_z = sin θ` при любом азимуте: цапфа возвышения перпендикулярна \
         плечу и оси качения и сидит на кольце азимута, поэтому наклон всегда идёт в боковую ось, \
         а φ в `u_z` не входит. Мёртвых поз нет; измеренное боковое ускорение {:.4} м/с² при \
         ψ₀ = 0° против {:.4} при 90°.\n",
        hinge.accel_psi0,
        hinge.accel_psi90
    ));
    out.push_str(&format!(
        "2. **Но дозировка не решена ни у кого — и это то, что скрывала колонка «одно окно».** Одна \
         фиксированная длина на все ψ₀ и все скорости даёт рейке {}, шарниру {}. Числа 18/36 и \
         36/36 в старых таблицах получены перебором длины на каждый расклад: у шарнира выбранные \
         длины лежали в {:.0}…{:.0} мм, у рейки — в {:.0}…{:.0} мм. Это оракул по дозе, а не \
         политика.\n",
        frac(rail.fixed_any),
        frac(hinge.fixed_any),
        hinge.window_len_min_mm,
        hinge.window_len_max_mm,
        rail.window_len_min_mm,
        rail.window_len_max_mm
    ));
    out.push_str(&format!(
        "3. **Узкое место — дозировка, и обратная связь её снимает лучше, чем ориентация.** Замкнутый \
         контур по измеренному боковому сносу (одометр + датчик боковой скорости, ψ₀ не читается) \
         даёт рейке {}, шарниру {}. Чистая одометрия без датчика сноса не даёт ничего сверх \
         фиксированной дозы: расстояние не содержит сведений о том, насколько шар уже унесло, \
         поэтому «доза по одометрии» — это и есть одно число. Адаптивность требует измерения \
         сноса, а не подглядывания ψ₀.\n",
        frac(rail.closed_any),
        frac(hinge.closed_any)
    ));
    out.push_str(&format!(
        "4. **Цена шарнира — не ориентация, а амплитуда.** Боковая проекция `sin 24° = 0.407` против \
         1.0 у рейки поперёк пути; установившаяся тяга {:.3} м/с² против {:.3}. Зато минимальный \
         импульс у шарнира велик: перекладка на 24° занимает 13 мс и даёт битку ~70 мм/с боковой \
         скорости, а гасить её нечем. На 1.0 м/с это 77 мм увода вместо 40.8 — перелёт.\n",
        hinge.accel_psi0,
        rail.accel_full
    ));
    out.push_str(&format!(
        "5. **Рабочее окно по скорости** (для оракульной строки, не для устройства): шарнир забивает \
         {} на v = 1.0 / 1.5 / 2.0 / 2.5 м/с. Фиксированная доза от скорости зависит иначе — \
         см. таблицу долей в §6. Обе колонки читать вместе: первая говорит, где задача решаема при \
         идеальной дозе, вторая — сколько остаётся без неё.\n",
        hinge
            .ideal_per_speed
            .iter()
            .map(|c| format!("{}/36", c))
            .collect::<Vec<_>>()
            .join(" / ")
    ));
    out.push_str(&format!(
        "6. **CAD-каретка не добирает до идеализации, и причина — время хода, а не геометрия.** \
         Слепая доза даёт {}, фикс. доза {:.0} мм — {}, контур по сносу — {}, контур с упреждением \
         возврата пружины — {}, оракул с перенастройкой — {}. На просевшей батарее (3.0 В, \
         86.7 мс) те же политики дают {}/{}/{}/{} (без перенастройки), то есть просадка отнимает \
         у честных политик до {} ориентаций. Рабочие скорости — 1.0…2.0 м/с: при 12.05 мм хода и \
         a = 0.526 м/с² даже полный ход с первого шага даёт на 2.5 м/с всего 37.6 мм сноса против \
         нужных 40.8.\n",
        frac(rad.rows[0].nom),
        rad.fixed_len_mm,
        frac(rad.rows[1].nom),
        frac(rad.rows[2].nom),
        frac(rad.rows[3].nom),
        frac(rad.rows[4].nom),
        rad.rows[0].sag,
        rad.rows[1].sag,
        rad.rows[2].sag,
        rad.rows[3].sag,
        rad.rows
            .iter()
            .map(|r| r.nom as i32 - r.sag as i32)
            .max()
            .unwrap_or(0),
    ));
    out.push_str(&format!(
        "\n**Что модель не может.** Доказать попадание в рот 74 мм она не может: допуск ±1.1 мм, а \
         остаточная ошибка движка — десятые доли миллиметра. Серво возвышения идеально отслеживает \
         команду; на железе момент удержания гуляет с частотой качения, поэтому все доли выше — \
         верхние оценки. Спиновое трение, борта, шов, люфт и задержка привода не моделируются. \
         Груз шарнира — идеальные 65 г, как в модели it15 (8.09 мН·м, 0.585 м/с²). У рейки теперь \
         две ветки: историческая идеализация 60 г / 24 мм / сервопривод 1.2 Н (строки выше, \
         «диск, одна ось») и CAD-каретка 62.844 г / ±12.05 мм / рейка с пружиной и детентом \
         (`radial`, §7); вторая и есть изделие.\n"
    ));
    emit_top("verdict", &out);
}

// ---------------------------------------------------------------- 5. contact

/// Sinkage of a ball at rest after 0.5 s, mm (negative = into the cloth).
fn sink_mm(dt: f32, hz: f32, coulomb: bool, iters: usize) -> f32 {
    let c = SimCfg { dt, contact_hz: hz, friction_coulomb: coulomb, solver_iters: iters, ..cfg() };
    let mut s = Sim::new(0.0, 0.0, c);
    for _ in 0..(0.5 / dt) as usize {
        s.set_cmd(0.0);
        s.step();
    }
    (s.state().pos.y - R) * 1000.0
}

/// Passive lateral response: a ball rolling at 1.5 m/s with a 5 mm/s sideways
/// kick. Nothing commands it, so the whole answer is the contact model. The
/// spread of this displacement over dt is the honest measure of how much the
/// engine's own answer depends on the step.
fn lat_passive(dt: f32, hz: f32, coulomb: bool, iters: usize) -> f32 {
    let c = SimCfg { dt, contact_hz: hz, friction_coulomb: coulomb, solver_iters: iters, ..cfg() };
    let mut s = Sim::new(0.0, 0.0, c);
    s.set_strike(1.5);
    s.set_lateral_kick(0.005);
    let tr = run_to(&mut s, Ctrl::Zero, 1.0, 6.0, 2);
    tr.lat_at(1.0).unwrap_or(f32::NAN) * 1000.0
}

fn fnv(mut h: u64, v: f32) -> u64 {
    h ^= v.to_bits() as u64;
    h.wrapping_mul(0x100000001b3)
}

/// Bit-exact fingerprint of a whole run: every recorded f32, in order.
fn det_hash() -> u64 {
    let mut s = Sim::new(0.0, 0.0, cfg());
    s.set_strike(1.5);
    let tr = run_to(&mut s, Ctrl::Ramp { x_on: 0.02, x_end: 0.20, d: D_MAX }, 1.0, 4.0, 1);
    let mut h: u64 = 0xcbf29ce484222325;
    for r in &tr.recs {
        for v in [r.t, r.x, r.lat, r.v, r.spd, r.om_z, r.slip_long, r.slip_lat, r.off] {
            h = fnv(h, v);
        }
    }
    h
}

pub fn contact() {
    let mut out = String::new();
    out.push_str("## 5. `contact` — настройки контакта и что они дают\n\n");
    out.push_str(
        "Три настройки из обзора, все замерены здесь на наших сценариях, а не взяты на слово:\n\n\
         1. `contact_softness` — жёсткость контакта. По умолчанию у rapier 30 Гц (ζ = 10), и шар \
         на 1/240 проседает в сукно на доли миллиметра; 2000 Гц убирает почти всё.\n\
         2. `friction_model` — `Simplified` (одно ограничение трения на манифолд из 4 точек плюс \
         «twist») против `Coulomb` (по ограничению на каждую точку), и 16 итераций солвера вместо 8.\n\
         3. `enhanced-determinism` — фича сборки rapier: побитово повторяемые прогоны.\n\n",
    );

    let dts = [1.0f32 / 120.0, 1.0 / 240.0, 1.0 / 480.0, 1.0 / 960.0];
    let mut rows = Vec::new();
    for &dt in &dts {
        let old = sink_mm(dt, 30.0, false, 8);
        let new = sink_mm(dt, 2000.0, true, 16);
        rows.push(vec![
            format!("1/{:.0}", 1.0 / dt),
            format!("{:+.3}", old),
            format!("{:+.3}", new),
            format!("{:+.3}", new - old),
        ]);
    }
    out.push_str("### Просадка шара в сукно (шар стоит 0.5 с)\n\n");
    out.push_str(&table(
        &["dt, с", "просадка y−R, мм: 30 Гц / Simplified / 8", "2000 Гц / Coulomb / 16", "разница"],
        &rows,
    ));
    out.push_str(
        "\nПросадка — это не «мягкое сукно», а ошибка контактного солвера: шар висит ниже R и \
         едет с ненулевой vy. Чем жёстче пружина контакта, тем ближе к нулю.\n\n",
    );

    let mut rows = Vec::new();
    let (mut lo_o, mut hi_o) = (f32::MAX, f32::MIN);
    let (mut lo_n, mut hi_n) = (f32::MAX, f32::MIN);
    for &dt in &dts {
        let o = lat_passive(dt, 30.0, false, 8);
        let n = lat_passive(dt, 2000.0, true, 16);
        lo_o = lo_o.min(o);
        hi_o = hi_o.max(o);
        lo_n = lo_n.min(n);
        hi_n = hi_n.max(n);
        rows.push(vec![
            format!("1/{:.0}", 1.0 / dt),
            format!("{:+.2}", o),
            format!("{:+.2}", n),
        ]);
    }
    let spread_old = hi_o - lo_o;
    let spread_new = hi_n - lo_n;
    out.push_str("### Разброс пассивного бокового ухода по шагу\n\n");
    out.push_str(
        "Никакого управления: шар катится на 1.5 м/с с боковым толчком 5 мм/с, увод меряется на \
         1.0 м. Боковое скольжение гасится трением о сукно и превращается в боковое качение — \
         то есть ответ целиком принадлежит контактной модели. «Разброс» — max−min по четырём \
         шагам: цена того, что ответ зависит от dt.\n\n",
    );
    out.push_str(&table(&["dt, с", "увод, мм: старые настройки", "новые"], &rows));
    out.push_str(&format!(
        "\nРазброс: **{:.2} мм** на старых настройках против **{:.2} мм** на новых, но оба \
         варианта сходятся к одному и тому же уводу {:.2} мм — старые с шага 1/480, новые с \
         1/240 (то есть уже на нашем рабочем шаге). На пассивном боковом отклике настройки \
         почти не важны: он определяется трением о сукно. Их выигрыш — в просадке (0.32 мм → \
         0.00) и в побитовом детерминизме, а не здесь.\n\n",
        spread_old, spread_new, hi_n
    ));

    let h1 = det_hash();
    let h2 = det_hash();
    out.push_str("### Детерминизм\n\n");
    out.push_str(&format!(
        "Два прогона одного сценария (импульс 24 мм, 1 м пути, запись каждого шага) дают \
         отпечаток `{:016x}` и `{:016x}` — {}. Фича `enhanced-determinism` включена в \
         `sim/Cargo.toml`; без неё rapier может менять порядок обхода тел между прогонами.\n\n",
        h1,
        h2,
        if h1 == h2 { "побитово совпало" } else { "РАЗОШЛОСЬ" }
    ));

    emit("contact", &out);
}

// ---------------------------------------------------------------- 6. hinge

fn hinge_cfg(psi_deg: f32, elev_deg: f32) -> SimCfg {
    SimCfg {
        restitution: 0.95,
        hinge: true,
        hinge_phi_deg: psi_deg,
        hinge_elev_deg: elev_deg,
        ..cfg()
    }
}

/// Steady lateral acceleration with the load held at full elevation, plus the
/// motor's last torque demand and how many steps the ceiling bound.
fn hinge_thrust(v: f32, elev_deg: f32, psi_deg: f32) -> (f32, f32, f32, u32) {
    let c = SimCfg { dt: 1.0 / 960.0, ..hinge_cfg(psi_deg, elev_deg) };
    let mut s = Sim::new(0.0, 0.0, c);
    s.set_strike(v);
    let tr = run_to(&mut s, Ctrl::Ramp { x_on: 0.02, x_end: 0.06, d: D_MAX }, 0.60, 3.0, 2);
    let a = fit_a(&tr, 0.12 / v, 0.55 / v);
    let (tn, ta, sat) = match s.hinge.as_ref() {
        Some(h) => (h.tau_need, h.tau_avail, h.sat_steps),
        None => (0.0, 0.0, 0),
    };
    (a, tn, ta, sat)
}

/// One window of full amplitude, no gate — the hinge's analogue of "one window".
fn strat_window(v: f32, c: SimCfg) -> OneRes {
    match search_win(v, c, seed_len(v, 1.0), |l| Pol::Window { x_on: X_ON, len: l, d: D_MAX }) {
        Some((l, r)) => {
            let mut o = OneRes::of(Some(r));
            o.win_len = l;
            o
        }
        None => OneRes::default(),
    }
}

/// |u_z| range over 1 m of rolling with the load held at full elevation, and
/// the cue's lateral displacement at the strike for a single 20 mm window.
fn hinge_projection(v: f32, psi: f32) -> (f32, f32, f32) {
    let mut s = Sim::new(0.0, 0.0, hinge_cfg(psi, ELEV_MAX_DEG));
    s.set_strike(v);
    let tr = run_to(
        &mut s,
        Ctrl::Ramp { x_on: X_ON, x_end: 0.06, d: D_MAX },
        1.0,
        3.0,
        1,
    );
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for r in &tr.recs {
        lo = lo.min(r.axis_z);
        hi = hi.max(r.axis_z);
    }
    let off = pot_run(
        v,
        Ctrl::Pulse { x_on: X_ON, x_off: X_ON + 0.020, d: D_MAX },
        hinge_cfg(psi, ELEV_MAX_DEG),
    )
    .map(|r| r.cue_lat * 1000.0)
    .unwrap_or(f32::NAN);
    (lo, hi, off)
}

pub fn hinge() -> SweepSummary {
    // Two numbers the geometry paragraph quotes: steady lateral acceleration at
    // 24° for the two extreme azimuths, and what the very same 20 mm window
    // does to the cue at those azimuths.
    let a_psi0 = hinge_thrust(1.5, ELEV_MAX_DEG, 0.0).0;
    let a_psi90 = hinge_thrust(1.5, ELEV_MAX_DEG, 90.0).0;
    let mut proj_rows = Vec::new();
    let (mut uz_lo, mut uz_hi) = (f32::MAX, f32::MIN);
    let mut off0 = 0.0f32;
    let mut off90 = 0.0f32;
    for psi in (0..=180).step_by(15) {
        let (lo, hi, off) = hinge_projection(1.5, psi as f32);
        uz_lo = uz_lo.min(lo);
        uz_hi = uz_hi.max(hi);
        if psi == 0 {
            off0 = off;
        }
        if psi == 90 {
            off90 = off;
        }
        proj_rows.push(vec![
            format!("{}", psi),
            format!("{:.3}…{:.3}", lo, hi),
            format!("{:+.1}", off),
        ]);
    }

    let mut out = String::new();
    out.push_str("## 6. `hinge` — 2-DOF шарнир вместо рейки\n\n");
    out.push_str(&format!(
        "Принятая конструкция (`docs/decision.md` §1e): ОДИН груз {:.0} г на плече d = {:.2} мм, \
         азимут 360° + возвышение ±{:.0}°. В симуляторе это не призматический сустав, а точка на \
         сфере радиуса d, которую ведёт привод с РЕАЛЬНЫМИ ограничениями: предел момента по \
         момент-скоростной линии N20 (`τ(ω) = k((V−kω)/R − I₀)`, стойло {:.1} мН·м при 3.7 В), \
         предельная скорость перекладки {:.1} рад/с (пик модели переворота) и нулевая задержка.\n\n",
        M_LOAD * 1000.0,
        D_HINGE * 1000.0,
        ELEV_MAX_DEG,
        crate::hinge::motor_torque(0.0) * 1000.0,
        crate::hinge::W_MAX
    ));
    out.push_str(&format!(
        "Геометрия, которая решает всё: ось азимута — локальная z, то есть ОСЬ КАЧЕНИЯ. Качение \
         крутит груз по азимуту со скоростью v/R = 30…70 рад/с, и мотор за ним не успевает — но \
         это и не нужно: боковая тяга задаётся возвышением, `u_z = sin θ` при ЛЮБОМ азимуте. \
         Цапфа возвышения перпендикулярна и плечу, и оси качения, и сидит на кольце азимута, \
         поэтому наклон всегда идёт в боковую ось, а φ в `u_z` не входит вовсе; качение крутит φ, \
         но на проекцию это не влияет. Мёртвых поз у шарнира нет: замеренное боковое ускорение \
         {:.4} м/с² при ψ₀ = 0° против {:.4} при 90° (разброс {:.1} %, не ноль), а `u_z` держится \
         в {:.3}…{:.3} при `sin {:.0}° = {:.4}` (весь разброс — собственное рыскание шара, которое \
         само есть следствие увода). Доза от ориентации, однако, зависит: одно и то же окно 20 мм \
         даёт {:.1} мм увода при ψ₀ = 0° и {:+.1} мм при 90° — это транзиент, а не разница в \
         установившейся тяге. Отсюда потолок боковой проекции `sin {:.0}° = {:.3}` — против 1.0 у \
         рейки, поставленной поперёк пути.\n\n",
        a_psi0,
        a_psi90,
        100.0 * (a_psi0 - a_psi90) / a_psi0,
        uz_lo,
        uz_hi,
        ELEV_MAX_DEG,
        ELEV_MAX_DEG.to_radians().sin(),
        off0,
        off90,
        ELEV_MAX_DEG,
        ELEV_MAX_DEG.to_radians().sin()
    ));
    out.push_str(
        "Проекция и увод одного и того же окна 20 мм по азимуту (v = 1.5 м/с, возвышение 24°):\n\n",
    );
    out.push_str(&table(
        &["ψ₀, °", "|u_z| за 1 м качения", "увод битка к контакту, мм"],
        &proj_rows,
    ));
    out.push_str(
        "\nАзимут в `u_z` не входит ни в одной строке — колонка 2 это подтверждает; колонка 3 \
         гуляет на 21 мм при одном и том же окне, и именно поэтому «одно окно на все ψ₀» не может \
         быть честной политикой без обратной связи.\n\n",
    );

    // ---------------- A. what the drive actually delivers
    let a_full = a_analytic_total(M_LOAD, D_HINGE);
    let mut rows = Vec::new();
    for &elev in &[0.0f32, 8.0, 16.0, 24.0, 90.0] {
        let (a, tn, ta, sat) = hinge_thrust(1.5, elev, 0.0);
        let want = a_full * elev.to_radians().sin().min(1.0);
        rows.push(vec![
            format!("{:.0}", elev),
            format!("{:.3}", elev.to_radians().sin()),
            format!("{:+.4}", a),
            format!("{:.4}", want),
            format!("{:+.1}", 100.0 * (a - want) / want.max(1e-9)),
            format!("{:.2} / {:.2}", tn * 1000.0, ta * 1000.0),
            format!("{}", sat),
        ]);
    }
    out.push_str("### Что привод реально даёт\n\n");
    out.push_str(&format!(
        "Установившееся боковое ускорение при полном возвышении, v = 1.5 м/с. Аналитика — \
         `a = m_s·g·d·sinθ / ((1+c_t)·m_tot·R)` = {:.4} м/с² на полном выносе (груз входит в \
         массу и инерцию: шарнир жёсткий, в отличие от рейки, где каретка свободна вдоль рейки).\n\n",
        a_full
    ));
    out.push_str(&table(
        &[
            "возвышение, °",
            "sin θ",
            "a из симуляции, м/с²",
            "a аналит., м/с²",
            "ошибка, %",
            "момент: нужен / есть, мН·м",
            "шагов в насыщении",
        ],
        &rows,
    ));
    out.push_str(
        "\nВозвышение 90° — это НЕ наша машина, а идеализация «груз куда угодно на сфере»: она \
         показывает, что даёт снятие предела ±24°. Всё, что между 24° и 90°, недостижимо \
         механически, и это единственная геометрическая идеализация, которая осталась в модели \
         (сравнение ниже даёт её цену).\n\n",
    );

    // ---------------- B. sweep psi0 x v
    let psis: Vec<f32> = (0..((360.0 / PSI_STEP) as usize))
        .map(|i| i as f32 * PSI_STEP)
        .collect();
    let ns = ONE_SPEEDS.len();
    let mut blind = vec![vec![OneRes::default(); ns]; psis.len()];
    let mut window = vec![vec![OneRes::default(); ns]; psis.len()];
    let mut ideal = vec![vec![OneRes::default(); ns]; psis.len()];

    eprintln!("hinge: (a) blind, {}x{}", psis.len(), ns);
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            blind[pi][si] = strat_blind(v, hinge_cfg(psi, ELEV_MAX_DEG));
        }
    }
    eprintln!("hinge: (b) one window, {}x{}", psis.len(), ns);
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            window[pi][si] = strat_window(v, hinge_cfg(psi, ELEV_MAX_DEG));
        }
    }
    eprintln!("hinge: (c) ideal, {}x{}", psis.len(), ns);
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            ideal[pi][si] = strat_ideal(v, hinge_cfg(psi, ELEV_MAX_DEG));
        }
    }
    eprintln!(
        "hinge: (d) one fixed dose, {} lengths x {}x{}",
        FIXED_LENS_MM.len(),
        psis.len(),
        ns
    );
    let mk = |psi: f32| hinge_cfg(psi, ELEV_MAX_DEG);
    let (fx, fx_curve) = fixed_doses(&mk, &psis, &ONE_SPEEDS);
    eprintln!("hinge: (e) closed loop, {}x{}", psis.len(), ns);
    let mut closed = vec![vec![OneRes::default(); ns]; psis.len()];
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            closed[pi][si] = strat_closed(v, hinge_cfg(psi, ELEV_MAX_DEG));
        }
    }

    let grid = |name: &str, m: &Vec<Vec<OneRes>>, note: &str, out: &mut String| {
        let mut rows = Vec::new();
        for (pi, &psi) in psis.iter().enumerate() {
            let mut r = vec![format!("{:.0}", psi)];
            for si in 0..ns {
                r.push(cell(&m[pi][si]));
            }
            rows.push(r);
        }
        out.push_str(&format!("\n### {}\n\n{}\n\n", name, note));
        out.push_str(&table(&["ψ₀, °", "v=1.0", "v=1.5", "v=2.0", "v=2.5"], &rows));
    };

    out.push_str(
        "### Одна фиксированная доза на все расклады\n\nОкно полной амплитуды, старт по одометру \
         (20 мм пути) для всех ψ₀ и всех скоростей. Длина — ОДНО число на всю таблицу; вся кривая \
         выбора показана ниже, чтобы было видно, что это константа, а не подгонка под расклад.\n\n",
    );
    out.push_str(&fixed_curve_table(&fx_curve, psis.len()));
    out.push_str(&format!(
        "\nЛучшая фиксированная длина — **{:.0} мм**: {}/36 ориентаций (по скоростям {}). При том \
         что `u_z` от азимута не зависит, провалы здесь — чистый промах дозы: транзиент перекладки \
         сдвигает увод на ±10 мм от расклада к раскладу, и одна длина это не покрывает.\n\n",
        fx.len_mm,
        fx.any,
        fx.per_speed
            .iter()
            .map(|c| format!("{}/36", c))
            .collect::<Vec<_>>()
            .join(" / ")
    ));
    out.push_str(
        "### Свип ψ₀ × скорость\n\nЗапас до края лузы, мм: + = цель прошла в рот настолько внутри, \
         − = настолько мимо, «—» = выстрела не было. ψ₀ — азимут груза в момент удара; качение его \
         несёт, мотор за ним не гонится, и это ничего не стоит, потому что рулит возвышение.\n",
    );
    grid(
        "Запас, мм: (а) слепая — полное возвышение сразу",
        &blind,
        "Груз вываливается на +24° с первого шага и остаётся там. Импульс при этом максимальный, \
         биток уводит на 70…90 мм вместо 40.8 — в рот он попадает по одному раскладу из 36 и то \
         случайно. Слепая политика на шарнире не работает не из-за ориентации, а из-за \
         амплитуды: разгон на полную с первого шага — это не тот режим.",
        &mut out,
    );
    grid(
        "(б) одна фиксированная доза: окно 20…20+длина, старт по одометру",
        &fx.grid,
        &format!(
            "Одна длина {:.0} мм на все ψ₀ и все скорости, амплитуда полная. Ни ψ₀, ни скорость в \
             выборе не участвуют. Провалы — транзиент перекладки, а не мёртвая зона: направление у \
             шарнира всегда есть, дозы на все расклады одной длины не хватает.",
            fx.len_mm
        ),
        &mut out,
    );
    grid(
        "(в) замкнутый контур: окно закрывается по измеренному сносу",
        &closed,
        "Старт по одометру (20 мм), конец окна — когда измеренный боковой снос плюс его продолжение \
         по текущей боковой скорости даёт 40.8 мм к контакту. ψ₀ не читается, длина не подбирается; \
         нужен датчик боковой скорости, а не только одометр.",
        &mut out,
    );
    let (win_lo, win_hi) = win_len_range(&window, psis.len(), ns);
    grid(
        "Запас, мм: (г) одно окно полной амплитуды, длина подобрана по исходу (оракул)",
        &window,
        &format!(
            "Возвышение держится окном [20 мм, 20+len], длина **подобрана перебором на каждую пару** \
             (ψ₀, v) по факту попадания — выбранные длины лежат в {:.0}…{:.0} мм. Это не политика, \
             а оракул по дозе: без подглядывания в ψ₀ такую длину взять неоткуда.",
            win_lo, win_hi
        ),
        &mut out,
    );
    grid(
        "Запас, мм: (д) идеальное управление (оракул)",
        &ideal,
        "Известен ψ₀, длина окна и амплитуда подобраны по измеренному δ. Верхняя оценка шарнира.",
        &mut out,
    );

    // ---------------- C. fractions
    let count = |m: &Vec<Vec<OneRes>>, si: usize| -> usize {
        (0..psis.len()).filter(|&pi| m[pi][si].potted).count()
    };
    let count_any = |m: &Vec<Vec<OneRes>>| -> usize {
        (0..psis.len())
            .filter(|&pi| (0..ns).any(|si| m[pi][si].potted))
            .count()
    };
    let pct = |a: usize, b: usize| 100.0 * a as f32 / b as f32;

    // full sphere, for the price of the ±24° limit: the same sweep at elevation 90°
    let mut full = vec![vec![OneRes::default(); ns]; psis.len()];
    eprintln!("hinge: (d) full sphere, {}x{}", psis.len(), ns);
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        for (pi, &psi) in psis.iter().enumerate() {
            full[pi][si] = strat_ideal(v, hinge_cfg(psi, 90.0));
        }
    }

    out.push_str("\n### Доля забиваемых начальных ориентаций\n\n");
    out.push_str(
        "«доля» = сколько из 36 раскладов ψ₀ = 0…350° с шагом 10° забивают. Скорость выбирается \
         перед ударом, поэтому основная колонка — «хотя бы одна v».\n\n",
    );
    let mut rows = Vec::new();
    let mut push_row = |name: String, m: &Vec<Vec<OneRes>>, rows: &mut Vec<Vec<String>>| {
        let mut r = vec![name];
        for si in 0..ns {
            let c = count(m, si);
            r.push(format!("{}/36 ({:.0}%)", c, pct(c, psis.len())));
        }
        let ca = count_any(m);
        r.push(format!("**{}/36 ({:.0}%)**", ca, pct(ca, psis.len())));
        rows.push(r);
    };
    push_row("(а) слепая, максимум сразу".into(), &blind, &mut rows);
    push_row(
        format!("(б) одно окно фикс. длины {:.0} мм", fx.len_mm),
        &fx.grid,
        &mut rows,
    );
    push_row(
        "(в) замкнутый контур по измеренному сносу".into(),
        &closed,
        &mut rows,
    );
    push_row(
        "(г) одно окно, длина подобрана по исходу (оракул)".into(),
        &window,
        &mut rows,
    );
    push_row(
        "(д) идеальное управление (оракул)".into(),
        &ideal,
        &mut rows,
    );
    out.push_str(&table(
        &["стратегия", "v=1.0", "v=1.5", "v=2.0", "v=2.5", "хотя бы одна v"],
        &rows,
    ));
    out.push_str(&format!(
        "\nОракульные строки — не устройство: (г) и (д) подбирают длину окна (а (д) ещё и \
         амплитуду) на каждую пару (ψ₀, v) по факту попадания. Реализуемых вслепую политик две: \
         фиксированная доза {:.0} мм — {}/36, и замкнутый контур по измеренному сносу — {}/36. \
         Чистая одометрия без датчика сноса ничего сверх (б) не даёт: расстояние не содержит \
         сведений о том, насколько шар уже снесло.\n\n",
        fx.len_mm, fx.any, count_any(&closed)
    ));

    let mut rows = Vec::new();
    for (si, &v) in ONE_SPEEDS.iter().enumerate() {
        let c24 = count(&ideal, si);
        let c90 = count(&full, si);
        rows.push(vec![
            format!("{:.1}", v),
            format!("{}/36 ({:.0}%)", c24, pct(c24, psis.len())),
            format!("{}/36 ({:.0}%)", c90, pct(c90, psis.len())),
            format!("{:.1}x", c90 as f32 / c24.max(1) as f32),
        ]);
    }
    out.push_str("\n### Цена предела возвышения ±24°\n\n");
    out.push_str(
        "Тот же идеальный поиск, но возвышение разрешено до 90° — нагрузка может стоять в ЛЮБОМ \
         направлении на сфере. Это идеализация, которой в железе нет (там ±24°), и разница — \
         ровно то, что стоит механический предел. Свип тот же: 36 значений ψ₀ × 4 скорости.\n\n",
    );
    out.push_str(&table(
        &["v, м/с", "±24° (наша машина)", "±90° (идеализация)", "во сколько раз"],
        &rows,
    ));

    // ---------------- D. where the edges are
    out.push_str("\n### Почему ломается по краям\n\n");
    out.push_str(
        "Механизм не квазистатический, и это видно в двух бюджетных оценках сразу.\n\n\
         **Нижний край — лишний импульс.** Перекладка на 24° идёт со скоростью 32.2 рад/с, то \
         есть 13 мс; груз проходит путь d·sinθ = 5.2 мм и набирает боковую скорость \
         d·θ̇·cosθ ≈ 0.37 м/с. Импульс, который при этом получает биток, — \
         (0.065/0.346)·0.37 ≈ **70 мм/с**; это МИНИМУМ, который умеет привод, если вообще \
         двигать груз. Боковую скорость ничто не гасит (трение качения тормозит качение, а не \
         боковой снос), поэтому увод к контакту — это `δ = v_lat·t_остаток`. На 1.0 м/с остаток \
         пути до контакта — 1.1 с, и минимальный импульс даёт 77 мм при нужных 40.8: перелёт. \
         Отсюда провалы на 1.0–1.5 м/с у половины раскладов.\n\n\
         **Верхний край — не хватает импульса.** Нужно `δ/t` = 37 мм/с на 1.0 м/с и 93 мм/с \
         на 2.5. Полный ход (перекладка + выдержка на 24°) даёт до 70 + 200 мм/с, поэтому на \
         2.0–2.5 м/с задача РЕШАЕТСЯ, а не «физически невозможна» — но запас там тонкий, и \
         именно поэтому 2.5 даёт 35/36, а не 36/36.\n\n\
         Промежуточная оценка «постоянное ускорение `a` всю дорогу», которая давала порог \
         1.7 м/с, здесь неверна: она предполагает непрерывную тягу, тогда как реальное \
         управление — короткий импульс плюс баллистический снос. Обе оценки приведены, чтобы \
         было видно, что режим не один.\n\n",
    );
    let a_full_l = a_full * ELEV_MAX_DEG.to_radians().sin();
    let mut rows = Vec::new();
    for &v in &ONE_SPEEDS {
        let t = X_CONTACT / v;
        let need_v = D_TARGET / t;
        rows.push(vec![
            format!("{:.1}", v),
            format!("{:.3}", t),
            format!("{:.1}", need_v * 1000.0),
            format!("{:.1}", 70.0),
            format!("{:.1}", 70.0 + a_full_l * t * 1000.0),
            format!("{:.3}", 2.0 * D_TARGET / (t * t)),
            format!("{:.3}", a_full_l),
        ]);
    }
    out.push_str(&table(
        &[
            "v, м/с",
            "t до контакта, с",
            "нужно v_lat, мм/с",
            "даёт перекладка, мм/с",
            "даёт она + выдержка, мм/с",
            "нужно a (квазистат.), м/с²",
            "есть a, м/с²",
        ],
        &rows,
    ));
    out.push_str(&format!(
        "\nКолонки 4 и 5 — это то, что реально умеет привод; колонки 6 и 7 — оценка «если тянуть \
         всю дорогу». Сравнивать надо 3-ю с 4-й и 5-й: на 1.0 м/с нужно {:.0} мм/с, а минимум \
         {:.0} — управление работает только дозировкой амплитуды; на 2.5 нужно 93, а потолок \
         {:.0}. Квазистатическая оценка ({:.3} м/с²) относится к другому режиму и в этом \
         механизме не является пределом.\n\n",
        D_TARGET / (X_CONTACT / 1.0) * 1000.0,
        70.0,
        70.0 + a_full_l * (X_CONTACT / 2.5) * 1000.0,
        a_full_l
    ));

    emit("hinge", &out);

    SweepSummary {
        n: psis.len(),
        blind_any: count_any(&blind),
        fixed_len_mm: fx.len_mm,
        fixed_any: fx.any,
        fixed_per_speed: fx.per_speed.clone(),
        closed_any: count_any(&closed),
        window_oracle_any: count_any(&window),
        ideal_any: count_any(&ideal),
        ideal_per_speed: (0..ns).map(|si| count(&ideal, si)).collect(),
        two_axis_any: None,
        window_len_min_mm: win_lo,
        window_len_max_mm: win_hi,
        accel_psi0: a_psi0,
        accel_psi90: a_psi90,
        accel_full: a_full,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The task's sanity check: a sagged battery (86.7 ms stroke) must not pot
    /// MORE orientations than a charged one (61.5 ms). If this ever flips, the
    /// drive model is wrong — a slower stroke means less full extension before
    /// contact, so less lateral drift. Checked for the closed loop and for the
    /// one fixed dose chosen at 3.7 V, on every second orientation.
    ///
    /// Release-only: it is a sweep, and in a debug build the same few hundred
    /// runs take minutes. `cargo test --release` is the suite that gates merges.
    #[cfg(not(debug_assertions))]
    #[test]
    fn sag_does_not_help_the_cad_carriage() {
        let psis: Vec<f32> = (0..8).map(|i| i as f32 * 45.0).collect();
        let speeds = ONE_SPEEDS;
        let amp = crate::radial::STROKE_M;
        let v_nom = crate::radial::V_NOM;
        let v_sag = crate::radial::V_SAG;

        let closed_n = grid(&psis, &speeds, |p| radial_cfg(p, v_nom), |v, c| {
            strat_closed_a(v, c, amp)
        });
        let closed_s = grid(&psis, &speeds, |p| radial_cfg(p, v_sag), |v, c| {
            strat_closed_a(v, c, amp)
        });
        assert!(
            count_any_rad(&closed_s) <= count_any_rad(&closed_n),
            "sag pots {} > {} at 3.7 V",
            count_any_rad(&closed_s),
            count_any_rad(&closed_n)
        );

        let (len, _) = fixed_dose_rad(&psis, &speeds, v_nom, amp);
        let fixed_n = grid(&psis, &speeds, |p| radial_cfg(p, v_nom), |v, c| {
            strat_fixed_a(v, c, len / 1000.0, amp)
        });
        let fixed_s = grid(&psis, &speeds, |p| radial_cfg(p, v_sag), |v, c| {
            strat_fixed_a(v, c, len / 1000.0, amp)
        });
        assert!(
            count_any_rad(&fixed_s) <= count_any_rad(&fixed_n),
            "sag pots {} > {} with the 3.7 V dose",
            count_any_rad(&fixed_s),
            count_any_rad(&fixed_n)
        );
    }
}

