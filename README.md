# fulcrum

Физический движок архитектуры Jolt на Rust, fixed-point only. Единый крейт.
Архитектурный эталон — JoltPhysics (открытый код как спецификация),
числовой путь — fixed3d (Q48.16 во всём, ~2.2× к float, бит-в-бит детерминизм).

## Политика чисел (антитеза IEEE 754)

- `Q64<FRAC>` / `Q32<FRAC>` на const-generics; боевой формат — `Fixed = Q64<16>`;
- f64 в боевых путях отсутствует; `to_f64`/`from_f64` — только тесты и дебаг;
- переполнение — паника (debug) / счётчик (release, `overflow-checks = true`);
- деление на 0 и sqrt(<0) — всегда паника: Inf/NaN не существуют;
- точная арифметика — дефолт (Add/Sub/Mul/Div); `wrapping_*` — только хеши/SIMD;
  `saturating_*` — осознанный выбор (интеграция позиций);
- триг — LUT (запечённая таблица, runtime только целые): ≤2–3 ulp;
- sqrt — целочисленный Ньютон в u128 с коррекцией: точный floor, ≤1 ulp;
- пороги сходимости — в единицах последнего разряда (`EPSILON`).

## Структура

```
src/prim.rs       Q64/Q32 fixed-point (const-generics), Fixed = Q64<16>
src/trig.rs       LUT sin/cos (runtime только целые)
src/trig_table.rs запечённая таблица (генератор: исторический tools/gen_trig_table.py)
src/hash.rs       FNV-1a 64 + StableHash (хеш-цепочки детерминизма)
src/recorder.rs   StateRecorder (реплеи/сейвстейты), SaveState
src/arena.rs      TempArena (bump-арена на шаг)
src/jobs.rs       JobSystem v0 (однопоточный, детерминизм по построению)
src/vec3.rs, quat.rs, mat44.rs, aabox.rs   математика в боевом формате
src/body.rs, body_manager.rs   тела (аналог JPH Physics/Body/*): BodyId [gen:8|idx:24]
src/broad_phase.rs   O(n²) под финальным API (quadtree — Фаза 5)
src/physics_system.rs   шаг: гравитация -> интеграция (симпл. Эйлер) -> сон
tests/determinism_golden.rs   кросс-языковой golden-хеш
tests/phase1_falling.rs   детерминизм падения, сон, пары бродфазы
docs/PLAN.md      план по фазам (корень стабилизируется: Фаза 4, Фаза 7)
```

## Сборка и тесты

```bash
cargo test
```

**Фаза 0 (числа) — закрыта.** **Фаза 1 (сцена, тела, интеграция) — на проверке.**
Форм пока нет: тела падают сквозь пол (по плану). Дальше — Фаза 2:
BoxShape, box-box manifold (SAT + клиппинг граней), контактный солвер, острова.

## Правила внесения изменений

1. Меняете арифметику Q64/Q32 или trig — golden-тест `determinism_golden`
   ОБЯЗАН упасть; пересчитайте константу зеркалом, не подгоняйте код под неё.
2. Новый тип с состоянием — реализует `StableHash` (порядок полей — комментарием).
3. `TODO(phaseN):` — контракт с будущим рефакторингом.
