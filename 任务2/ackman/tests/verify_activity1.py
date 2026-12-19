"""Activity 1 verification script (works without desktop host GCC).

1. Checks that task2/task2.c and tests/test_activity1.c pass strict C99 checks
   with the installed arm-none-eabi-gcc toolchain.
2. Parses the core calculation expressions in task2/task2.c to confirm they
   implement the expected Activity 1 formulas and keep Activity 2 stubs intact.
3. Simulates the exact IEEE-754 float32 (ctypes.c_float) unclipped multi-cycle
   sequences from tests/test_activity1.c (including error sign change and
   negative delta vs. negative total duty) and prints Markdown-ready test tables.
"""
from __future__ import annotations

import ctypes
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TASK2_C = ROOT / "task2" / "task2.c"
TASK2_H = ROOT / "task2" / "task2.h"
TEST_C = ROOT / "tests" / "test_activity1.c"
ARM_GCC = Path(r"D:\eide-tools\xpack-arm-none-eabi-gcc-15.2.1-1.1\bin\arm-none-eabi-gcc.exe")


def f32(val: float) -> float:
    return ctypes.c_float(val).value


def near(a: float, b: float, tol: float = 1e-4) -> bool:
    return abs(a - b) < tol


def check_c99_compile() -> None:
    if not ARM_GCC.exists():
        raise FileNotFoundError(f"arm-none-eabi-gcc not found at {ARM_GCC}")
    with tempfile.TemporaryDirectory(prefix="ackman-act1-") as tmpdir:
        obj = Path(tmpdir) / "task2.o"
        subprocess.run(
            [
                str(ARM_GCC), "-mcpu=cortex-m3", "-mthumb",
                "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
                "-I", str(ROOT / "task2"),
                "-c", str(TASK2_C), "-o", str(obj),
            ],
            check=True,
        )
        subprocess.run(
            [
                str(ARM_GCC), "-mcpu=cortex-m3", "-mthumb",
                "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
                "-fsyntax-only",
                "-I", str(ROOT / "task2"),
                str(TEST_C),
            ],
            check=True,
        )
    print("[PASS] Strict C99 compile check (task2.c & test_activity1.c) with 0 warnings.")


def strip_c_comments(text: str) -> str:
    return re.sub(r"/\*.*?\*/", "", text, flags=re.S)


def extract_function_body(code: str, func_name: str) -> str:
    m = re.search(rf"\b{func_name}\s*\([^)]*\)\s*\{{", code)
    if not m:
        raise AssertionError(f"Function {func_name} not found in task2.c")
    start = m.end()
    depth = 1
    idx = start
    while idx < len(code) and depth > 0:
        if code[idx] == "{":
            depth += 1
        elif code[idx] == "}":
            depth -= 1
        idx += 1
    return code[start : idx - 1]


def check_task2_source_formulas() -> None:
    raw = TASK2_C.read_text(encoding="utf-8")
    code = strip_c_comments(raw)

    pos_body = " ".join(extract_function_body(code, "position_pid").split())
    inc_body = " ".join(extract_function_body(code, "incremental_pid").split())

    pos_checks = [
        "*p_out = kp * error;",
        "*i_out = *i_out + ki * error;",
        "*i_out = integral_limit(*i_out, i_limit);",
        "*d_out = kd * (error - last_error);",
        "output = *p_out + *i_out + *d_out;",
        "output = output_limit(output, out_limit);",
        "return output;",
    ]
    for snippet in pos_checks:
        assert snippet in pos_body, f"Missing in position_pid: {snippet}"

    inc_checks = [
        "*p_out = kp * (error - last_error);",
        "*i_out = *i_out + ki * error;",
        "*i_out = integral_limit(*i_out, i_limit);",
        "delta_i = *i_out - last_integral;",
        "*d_out = kd * (error - 2.0f * last_error + prev_error);",
        "output = *output_state + *p_out + delta_i + *d_out;",
        "*output_state = output;",
        "output = output_limit(output, out_limit);",
        "return output;",
    ]
    for snippet in inc_checks:
        assert snippet in inc_body, f"Missing in incremental_pid: {snippet}"

    # Verify Activity 2 helper functions remain pass-through stubs
    assert "return integral;" in extract_function_body(code, "integral_limit")
    assert "(void)limit;" in extract_function_body(code, "integral_limit")
    assert "return output;" in extract_function_body(code, "output_limit")
    assert "(void)limit;" in extract_function_body(code, "output_limit")
    assert "return target;" in extract_function_body(code, "rampFilter")
    assert "(void)last_output;" in extract_function_body(code, "rampFilter")
    assert "return input;" in extract_function_body(code, "averageFilter")
    assert "(void)history;" in extract_function_body(code, "averageFilter")

    print("[PASS] Source formula check: Activity 1 complete, Activity 2 stubs intact.")


def position_pid_f32(
    error: float, last_error: float,
    kp: float, ki: float, kd: float,
    i_state: float,
) -> tuple[float, float, float, float]:
    e, le = f32(error), f32(last_error)
    kp, ki, kd, i_s = f32(kp), f32(ki), f32(kd), f32(i_state)
    p_out = f32(kp * e)
    i_out = f32(i_s + f32(ki * e))  # integral_limit pass-through in Activity 1
    d_out = f32(kd * f32(e - le))
    out = f32(f32(p_out + i_out) + d_out)  # output_limit pass-through in Activity 1
    return out, p_out, i_out, d_out


def incremental_pid_f32(
    error: float, last_error: float, prev_error: float,
    output_state: float, kp: float, ki: float, kd: float,
    i_state: float,
) -> tuple[float, float, float, float, float, float]:
    e, le, pe = f32(error), f32(last_error), f32(prev_error)
    st, kp, ki, kd, i_s = f32(output_state), f32(kp), f32(ki), f32(kd), f32(i_state)
    last_integral = i_s
    p_out = f32(kp * f32(e - le))
    i_out = f32(i_s + f32(ki * e))  # integral_limit pass-through in Activity 1
    delta_i = f32(i_out - last_integral)
    d_out = f32(kd * f32(f32(e - f32(2.0 * le)) + pe))
    out = f32(f32(f32(st + p_out) + delta_i) + d_out)
    new_state = out  # unclipped accumulator saved before output_limit
    delta_u = f32(f32(p_out + delta_i) + d_out)
    return out, new_state, p_out, i_out, d_out, delta_u


def run_tables() -> None:
    kp, ki, kd = 2.0, 0.5, 0.0
    print("\n### 1. 位置式速度 PI（position_pid, Kd=0）未触限逐周期测试记录")
    print(f"测试参数：`Kp = {kp}`，`Ki = {ki}`，`Kd = {kd}`（退化为纯 PI），`i_limit = 100.0`，`out_limit = 100.0`，初始 `I = 0.0`")
    print("| 周期 | e(k) | e(k-1) | Kp/Ki/Kd | P项 | 累计I项 | D项 | 预期占空比(%) | 实际返回值(%) | 状态说明 |")
    print("|---:|---:|---:|:---:|---:|---:|---:|---:|---:|---|")

    pos_steps = [
        (10.0,  8.0,  20.0,  5.0, 0.0, 25.0, "正向加速，P/I 均为正，D=0"),
        (10.0, 10.0,  20.0, 10.0, 0.0, 30.0, "误差保持不变，I 累加"),
        ( 4.0, 10.0,   8.0, 12.0, 0.0, 20.0, "误差减小，P 回落，I 继续累加"),
        (-6.0,  4.0, -12.0,  9.0, 0.0, -3.0, "误差变号(+->-)，I 回退，总输出翻负(反向/制动)"),
        (-6.0, -6.0, -12.0,  6.0, 0.0, -6.0, "负误差保持，I 继续减小"),
        ( 0.0, -6.0,   0.0,  6.0, 0.0,  6.0, "误差归零，靠累计 I 维持稳态输出"),
    ]
    i_state = 0.0
    for k, (e, le, ep, ei, ed, eout, note) in enumerate(pos_steps, start=1):
        out, p, i_state, d = position_pid_f32(e, le, kp, ki, kd, i_state)
        assert near(p, ep) and near(i_state, ei) and near(d, ed) and near(out, eout)
        print(f"| {k} | {e:.1f} | {le:.1f} | {kp:.1f}/{ki:.1f}/{kd:.1f} | {p:.1f} | {i_state:.1f} | {d:.1f} | {eout:.1f} | {out:.1f} | {note} |")

    print("\n### 2. 增量式速度 PI（incremental_pid, Kd=0）未触限逐周期测试记录")
    print(f"测试参数：`Kp = {kp}`，`Ki = {ki}`，`Kd = {kd}`（等价于 `Pwm += Kp*(e[k]-e[k-1]) + Ki*e[k]`），`i_limit = 100.0`，`out_limit = 100.0`，初始 `output_state = 20.0`，初始 `I = 0.0`")
    print("| 周期 | e(k) | e(k-1) | e(k-2) | ΔP项 | 累计I项 | ΔD项 | 输出增量Δu | 预期占空比(%) | 实际返回值(%) | 状态说明 |")
    print("|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|")

    inc_steps = [
        (10.0,  8.0,  7.0,   4.0,  5.0, 0.0,   9.0, 29.0, "正向增量(+9)，总输出增至 +29%"),
        (10.0, 10.0,  8.0,   0.0, 10.0, 0.0,   5.0, 34.0, "误差不变，ΔP=0，纯靠 ΔI=+5 增至 +34%"),
        ( 4.0, 10.0, 10.0, -12.0, 12.0, 0.0, -10.0, 24.0, "负增量(-10)，总输出 +24% 仍正向驱动"),
        (-6.0,  4.0, 10.0, -20.0,  9.0, 0.0, -23.0,  1.0, "误差变号(+->-)，总输出降至 +1% 仍微正向"),
        (-6.0, -6.0,  4.0,   0.0,  6.0, 0.0,  -3.0, -2.0, "负增量(-3)，总输出翻负 -2%(反向/制动)"),
        ( 0.0, -6.0, -6.0,  12.0,  6.0, 0.0,  12.0, 10.0, "误差归零，Δu=+12 恢复正向维持"),
    ]
    i_state = 0.0
    state = 20.0
    for k, (e, le, pe, ep, ei, ed, edu, eout, note) in enumerate(inc_steps, start=1):
        out, state, p, i_state, d, du = incremental_pid_f32(e, le, pe, state, kp, ki, kd, i_state)
        assert near(p, ep) and near(i_state, ei) and near(d, ed) and near(du, edu) and near(out, eout)
        assert near(state, out)
        print(f"| {k} | {e:.1f} | {le:.1f} | {pe:.1f} | {p:.1f} | {i_state:.1f} | {d:.1f} | {du:+.1f} | {eout:.1f} | {out:.1f} | {note} |")

    print("\n### 3. `task2.h` 默认参数（纯 P 控制，位置式）核对")
    hdr = TASK2_H.read_text(encoding="utf-8")
    assert re.search(r"#define\s+TASK2_LEFT_KP\s+1\.0f", hdr)
    assert re.search(r"#define\s+TASK2_LEFT_KI\s+0\.0f", hdr)
    assert re.search(r"#define\s+TASK2_LEFT_KD\s+0\.0f", hdr)
    assert re.search(r"#define\s+TASK2_PID_INCREMENTAL\s+0\b", hdr)
    last = 0.0
    i_state = 0.0
    for e in (10.0, 20.0, 0.0, -15.0):
        out, p, i_state, d = position_pid_f32(e, last, 1.0, 0.0, 0.0, i_state)
        assert near(out, e) and near(p, e) and near(i_state, 0.0) and near(d, 0.0)
        last = e
    print("默认参数 `Kp=1.0, Ki=0.0, Kd=0.0, TASK2_PID_INCREMENTAL=0` 验证通过（`e=[10, 20, 0, -15]` -> `out=[10, 20, 0, -15]`）。")


def main() -> int:
    check_c99_compile()
    check_task2_source_formulas()
    run_tables()
    print("\nPASS: Activity 1 verification complete.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
