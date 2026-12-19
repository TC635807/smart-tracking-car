"""Activity 3 fixed-distance speed verification calculator.

Usage:
    python calc_speed.py --target 0.30 --distance 2.0 --times 6.72 6.65 6.81
Or run without arguments for interactive input.
"""
import argparse


def compute(target: float, distance: float, times: list[float]) -> None:
    speeds = [distance / t for t in times]
    avg_speed = sum(speeds) / len(speeds)
    rel_err = abs(avg_speed - target) / target * 100.0

    print("\n=== 固定路段计时验速结果 ===")
    print("| 测次 | 设定车速 (m/s) | 距离 (m) | 用时 (s) | 平均车速 (m/s) |")
    print("|---:|---:|---:|---:|---:|")
    for idx, (t, v) in enumerate(zip(times, speeds), start=1):
        print(f"| {idx} | {target:.3f} | {distance:.3f} | {t:.3f} | {v:.4f} |")
    print(f"| **均值** | — | — | {sum(times)/len(times):.3f} | **{avg_speed:.4f}** |")
    print(f"\n总平均车速: {avg_speed:.4f} m/s")
    print(f"设定车速  : {target:.4f} m/s")
    print(f"绝对误差  : {avg_speed - target:+.4f} m/s")
    print(f"相对误差  : {rel_err:.2f}%\n")


def main() -> None:
    parser = argparse.ArgumentParser(description="Task 2 Activity 3 speed calculator")
    parser.add_argument("--target", type=float, help="Target speed (m/s)")
    parser.add_argument("--distance", type=float, help="Measured distance (m)")
    parser.add_argument("--times", type=float, nargs="+", help="Timing runs (s)")
    args = parser.parse_args()

    if args.target is not None and args.distance is not None and args.times:
        compute(args.target, args.distance, args.times)
        return

    target = float(input("请输入设定车速 (m/s，例如 0.30): ").strip())
    distance = float(input("请输入固定路段距离 (m，例如 2.0): ").strip())
    raw_times = input("请输入各次用时 (s，用空格分隔，至少3次，例如 6.72 6.65 6.81): ").strip()
    times = [float(x) for x in raw_times.split()]
    if len(times) < 3:
        print("提示：指导书要求同一设定速度至少测 3 次。")
    compute(target, distance, times)


if __name__ == "__main__":
    main()
