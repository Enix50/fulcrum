#!/usr/bin/env python3
"""Офлайн-зеркало Фазы 0: SIN_TABLE и GOLDEN_HASH.

Запуск:
    python tools/gen_trig_table.py --check   # сверка с Rust-исходниками
    python tools/gen_trig_table.py           # печать таблицы и хеша

Источник истинности для таблицы — double из math.sin, однократно запечённый
в src/trig_table.rs. Источник истинности для хеша — эта целочисленная цепочка:
Rust не должен её «догонять», наоборот, Rust-тест обязан дать то же число.
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path

FRAC_BITS = 16
ONE = 1 << FRAC_BITS
STEPS = 1024
TWO_PI_RAW = 411775  # round(2π * 2^16), та же константа, что в trig.rs
QUARTER_RAW = TWO_PI_RAW // 4

FNV_OFFSET = 14695981039346656037
FNV_PRIME = 1099511628211
GOLDEN_HASH = 3686248336813094880


def gen_table() -> list[int]:
    return [round(math.sin(k * (math.pi / 2) / STEPS) * ONE) for k in range(STEPS + 1)]


def sin_raw(x: int, table: list[int]) -> int:
    w = x % TWO_PI_RAW
    num = w * (STEPS * 4)
    k = num // TWO_PI_RAW
    t = (num % TWO_PI_RAW) * STEPS // TWO_PI_RAW
    q = k // STEPS
    i = k % STEPS

    def lerp(a: int, b: int) -> int:
        return (a * (STEPS - t) + b * t + STEPS // 2) >> 10

    if q == 0:
        return lerp(table[i], table[i + 1])
    if q == 1:
        return lerp(table[STEPS - i], table[STEPS - i - 1])
    if q == 2:
        return -lerp(table[i], table[i + 1])
    return -lerp(table[STEPS - i], table[STEPS - i - 1])


def cos_raw(x: int, table: list[int]) -> int:
    return sin_raw(x + QUARTER_RAW, table)


def fixed_sqrt(raw: int) -> int:
    """Зеркало Q64::sqrt: u128-Ньютон + коррекция до точного floor."""
    assert raw >= 0
    if raw == 0:
        return 0
    n = raw << FRAC_BITS
    x = 1 << ((n.bit_length() + 1) // 2)
    for _ in range(12):
        x = (x + n // x) >> 1
    while x * x > n:
        x -= 1
    return x


def fnv1a_bytes(h: int, data: bytes) -> int:
    for b in data:
        h ^= b
        h = (h * FNV_PRIME) & 0xFFFFFFFFFFFFFFFF
    return h


def hash_i64(h: int, v: int) -> int:
    return fnv1a_bytes(h, v.to_bytes(8, "little", signed=True))


def golden_chain(table: list[int]) -> int:
    """Тот же порядок операций, что в tests/determinism_golden.rs."""
    h = FNV_OFFSET
    for i in range(1000):
        a = (1000 + i) << FRAC_BITS
        t = ((i * 1337) % 100000) * ONE + 12345
        x = (t * a) >> FRAC_BITS
        x = x + (42 << FRAC_BITS) - (7 << FRAC_BITS)
        x = (x << FRAC_BITS) // a
        r = fixed_sqrt(x) if x >= 0 else -fixed_sqrt(-x)
        for v in (r, sin_raw(r, table), cos_raw(r, table)):
            h = hash_i64(h, v)
    return h


def rust_table() -> list[int]:
    text = (Path(__file__).resolve().parents[1] / "src" / "trig_table.rs").read_text(encoding="utf-8")
    body = text.split("SIN_TABLE", 1)[1].split("=", 1)[1].split(";", 1)[0]
    return [int(n) for n in re.findall(r"-?\d+", body)]


def rust_golden() -> int:
    text = (Path(__file__).resolve().parents[1] / "tests" / "determinism_golden.rs").read_text(encoding="utf-8")
    return int(re.search(r"GOLDEN_HASH:\s*u64\s*=\s*(\d+)", text).group(1))


def format_table(table: list[int]) -> str:
    rows = []
    for start in range(0, len(table), 16):
        rows.append("    " + ", ".join(f"{v:6d}" for v in table[start:start + 16]) + ",")
    return "[\n" + "\n".join(rows) + "\n]"


def main() -> int:
    table = gen_table()
    h = golden_chain(table)
    if "--check" in sys.argv:
        ok = True
        if table != rust_table():
            print("SIN_TABLE: расхождение с src/trig_table.rs")
            ok = False
        if h != GOLDEN_HASH or h != rust_golden():
            print(f"GOLDEN_HASH: зеркало даёт {h}, ожидалось {GOLDEN_HASH}")
            ok = False
        print("mirror ok" if ok else "mirror FAILED")
        return 0 if ok else 1
    print(f"GOLDEN_HASH = {h}")
    print("pub const SIN_TABLE: [i64; 1025] = " + format_table(table) + ";")
    return 0


if __name__ == "__main__":
    sys.exit(main())
