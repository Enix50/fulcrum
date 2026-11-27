//! LUT-тригонометрия Q48.16 — детерминированная замена libm.
//!
//! Таблица сгенерирована офлайн (Python, double) и запечена в trig_table.rs —
//! runtime использует ТОЛЬКО целые операции: sin/cos бит-в-бит на любой
//! платформе (в отличие от libm, где результат зависит от реализации libm).
//! Измеренная точность: |sin err| ≤ 2 ulp, |cos err| ≤ 3 ulp на [-8π, 8π].
//!
//! TODO(phase2+): триг появляется только здесь и в Quat::from_axis_angle.
//! Горячие пути (солвер, narrow phase) — без углов вообще: кватернионы и
//! матрицы. Закрыть TODO, когда constraint-код их не запросит.

use crate::trig_table::SIN_TABLE;

pub(crate) const STEPS: i64 = 1024; // шагов LUT на π/2
/// 2π в Q48.16: round(2π · 65536) = 411775. Квантование — сознательно:
/// дальнейшая математика опирается только на эту целую константу.
pub(crate) const TWO_PI_RAW: i64 = 411775;
pub(crate) const QUARTER_RAW: i64 = TWO_PI_RAW / 4;

/// sin(x) для сырых Q48.16. Порядок операций зафиксирован — не «оптимизировать»
/// перестановкой, это меняет битовый результат (guard: golden-хеш в тестах).
pub(crate) fn sin_raw(x: i64) -> i64 {
    let w = x.rem_euclid(TWO_PI_RAW); // [0, 2π)
    let num = w as i128 * (STEPS as i128 * 4);
    let k = (num / TWO_PI_RAW as i128) as i64; // узел таблицы, [0, 4095]
    // дробная позиция внутри шага — ОТДЕЛЬНО от индекса узла:
    // путать их = ошибка ~1 шаг LUT (ловится golden-тестом).
    let t = ((num % TWO_PI_RAW as i128) * STEPS as i128 / TWO_PI_RAW as i128) as i64;
    let q = k / STEPS;
    let i = (k % STEPS) as usize;

    let lerp = |a: i64, b: i64| {
        ((a as i128 * (STEPS as i128 - t as i128) + b as i128 * t as i128 + STEPS as i128 / 2)
            >> 10) as i64
    };

    match q {
        0 => lerp(SIN_TABLE[i], SIN_TABLE[i + 1]),
        1 => lerp(SIN_TABLE[(STEPS as usize) - i], SIN_TABLE[(STEPS as usize) - i - 1]),
        2 => -lerp(SIN_TABLE[i], SIN_TABLE[i + 1]),
        _ => -lerp(SIN_TABLE[(STEPS as usize) - i], SIN_TABLE[(STEPS as usize) - i - 1]),
    }
}

/// cos(x) = sin(x + π/2). Повторное сворачивание — внутри sin_raw.
pub(crate) fn cos_raw(x: i64) -> i64 {
    sin_raw(x + QUARTER_RAW)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quadrants_symmetric() {
        // Свойства симметрии — ловят рассинхрон индексации LUT.
        // Точные значения сверены построчным зеркалом (tools/gen_trig_table.py):
        // assert_eq!(sin(π), 0) намеренно НЕТ — зеркало даёт 1, это 1 ulp, не баг.
        assert_eq!(sin_raw(0), 0);
        assert_eq!(sin_raw(TWO_PI_RAW / 4), SIN_TABLE[STEPS as usize]); // sin(π/2)=1
        assert!(sin_raw(TWO_PI_RAW / 2).abs() <= 2); // sin(π): 1 ulp от нуля
        assert_eq!(sin_raw(TWO_PI_RAW), 0); // wrap: в точности 2π — 0
        assert_eq!(cos_raw(0), SIN_TABLE[STEPS as usize]); // cos(0)=1
        // Округление 2π: 4·QUARTER ≠ TWO_PI (411772 ≠ 411775) — осознанно,
        // wrap гасит расхождение: 10^6 оборотов — в точности 0.
        assert_eq!(sin_raw(TWO_PI_RAW * 1_000_000), 0);
    }
}
