import argparse
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_data(path, x_key, y_key):
    with open(path, "r", encoding="utf-8") as f:
        rows = json.load(f)
    if not isinstance(rows, list) or not rows:
        raise ValueError("JSON must contain a non-empty list of objects")
    xs = np.array([float(r[x_key]) for r in rows], dtype=float)
    ys = np.array([float(r[y_key]) for r in rows], dtype=float)
    if xs.size < 3:
        raise ValueError("Need at least 3 data points")
    return xs, ys


def fit(xs, ys, degree):
    coeffs_desc = np.polyfit(xs, ys, degree)
    coeffs_asc = coeffs_desc[::-1]
    pred = np.polyval(coeffs_desc, xs)
    ss_res = float(np.sum((ys - pred) ** 2))
    ss_tot = float(np.sum((ys - np.mean(ys)) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot != 0 else float("nan")
    rmse = float(np.sqrt(np.mean((ys - pred) ** 2)))
    return coeffs_asc, r2, rmse


def loocv_rmse(xs, ys, degree):
    n = xs.size
    if degree >= n - 1:
        return float("nan")
    errors = []
    for i in range(n):
        mask = np.ones(n, dtype=bool)
        mask[i] = False
        coeffs_desc = np.polyfit(xs[mask], ys[mask], degree)
        pred_i = np.polyval(coeffs_desc, xs[i])
        errors.append(ys[i] - pred_i)
    return float(np.sqrt(np.mean(np.array(errors) ** 2)))


def evaluate(xs, ys, degrees):
    results = []
    for d in degrees:
        coeffs, r2, rmse = fit(xs, ys, d)
        cv = loocv_rmse(xs, ys, d)
        results.append((d, coeffs, r2, rmse, cv))
    candidates = [r for r in results if not np.isnan(r[4])]
    if candidates:
        best = min(candidates, key=lambda r: (r[4], r[0]))
    else:
        best = min(results, key=lambda r: (r[3], r[0]))
    return results, best


def java_snippet(coeffs, method_name="computeVelocity"):
    degree = len(coeffs) - 1
    prefix = method_name if method_name else "value"
    terms = " + ".join(
        f"{prefix}C{i} * d**{i}" if i > 1 else (f"{prefix}C1 * d" if i == 1 else f"{prefix}C0")
        for i in range(degree + 1)
    )
    lines = []
    lines.append(f"private double {method_name}(double dist) {{")
    lines.append(
        f"        // tune regression: {method_name} = {terms.replace(' * ', '*').replace('d**', 'd^').replace('d^1', 'd')}"
    )
    for i, c in enumerate(coeffs):
        lines.append(f"        final double {prefix}C{i} = {format(c, '.12g')};")
    if degree == 0:
        horner = f"{prefix}C0"
    elif degree == 1:
        horner = f"{prefix}C0 + dist * {prefix}C1"
    else:
        inner = f"{prefix}C{degree}"
        for i in range(degree - 1, 0, -1):
            wrapped = inner if " " not in inner and "(" not in inner else f"({inner})"
            inner = f"{prefix}C{i} + dist * {wrapped}"
        wrapped = inner if " " not in inner and "(" not in inner else f"({inner})"
        horner = f"{prefix}C0 + dist * {wrapped}"
    lines.append(f"        return {horner};")
    lines.append("    }")
    return "\n".join(lines)


def default_method_name(y_key, index, names):
    if index < len(names) and names[index]:
        return names[index]
    return "compute" + y_key[:1].upper() + y_key[1:]


def parse_use(value, y_keys):
    pairs = []
    parts = [p.strip() for p in value.split(",") if p.strip()]
    if not parts:
        return pairs
    if all(":" not in p for p in parts):
        if len(parts) == 1:
            degree = int(parts[0])
            for k in y_keys:
                pairs.append((k, degree))
        else:
            for k, p in zip(y_keys, parts):
                pairs.append((k, int(p)))
    else:
        for p in parts:
            key, deg = p.split(":", 1)
            pairs.append((key.strip(), int(deg.strip())))
    return pairs


def main():
    parser = argparse.ArgumentParser(description="Train polynomial regressions from a JSON dataset.")
    parser.add_argument("data", nargs="?", default="17_11_2026_tuning.json", help="Path to JSON file")
    parser.add_argument("--file", dest="file", help="Path to JSON file (overrides positional)")
    parser.add_argument("--x-key", default="dist", help="Key used as independent variable")
    parser.add_argument(
        "--y-keys", default="vel,hood", help="Comma-separated dependent variables to regress against x-key"
    )
    parser.add_argument("--y-key", dest="y_key", help="Single dependent variable (overrides --y-keys)")
    parser.add_argument("--use", metavar="SPEC", help="Emit Java snippet: 'key:degree' pairs or bare degree")
    parser.add_argument(
        "--method-names", default="computeVelocity,computeHood",
        help="Comma-separated Java method names matching --y-keys order",
    )
    parser.add_argument("--degrees", default="1,2,3,4,5", help="Comma-separated degrees to evaluate in default mode")
    parser.add_argument("--plot-output", default="regression_plot.png", help="Output path for the plot")
    args = parser.parse_args()

    path = args.file if args.file else args.data

    y_keys = [args.y_key] if args.y_key else [k.strip() for k in args.y_keys.split(",") if k.strip()]
    if not y_keys:
        raise ValueError("At least one y-key is required")
    method_names = [m.strip() for m in args.method_names.split(",") if m.strip()]

    with open(path, "r", encoding="utf-8") as f:
        rows = json.load(f)
    if not isinstance(rows, list) or not rows:
        raise ValueError("JSON must contain a non-empty list of objects")
    xs = np.array([float(r[args.x_key]) for r in rows], dtype=float)
    n = xs.size

    requested = [int(d.strip()) for d in args.degrees.split(",") if d.strip()]
    degrees = sorted({d for d in requested if 1 <= d <= n - 1})
    if not degrees:
        raise ValueError("No valid degrees to evaluate")

    all_results = {}
    for y_key in y_keys:
        ys = np.array([float(r[y_key]) for r in rows], dtype=float)
        results, best = evaluate(xs, ys, degrees)
        all_results[y_key] = (ys, results, best)

    if args.use is not None:
        pairs = parse_use(args.use, y_keys)
        for y_key, degree in pairs:
            if degree < 0 or degree > n - 1:
                raise ValueError(f"Degree for {y_key} must be between 0 and {n - 1}")
            ys = np.array([float(r[y_key]) for r in rows], dtype=float)
            coeffs, r2, rmse = fit(xs, ys, degree)
            method_name = default_method_name(y_key, y_keys.index(y_key), method_names)
            print(java_snippet(coeffs, method_name=method_name))
            print(f"# {y_key}: degree {degree}, R^2={r2:.4f}, RMSE={rmse:.4f}")
            print()
        return

    print("Degree | R^2      | RMSE     | LOOCV RMSE")
    for y_key in y_keys:
        _, results, best = all_results[y_key]
        print("-" * 42)
        print(f"target={y_key}  (suggested degree {best[0]})")
        for d, coeffs, r2, rmse, cv in results:
            marker = "  <- suggested" if d == best[0] else ""
            cv_str = f"{cv:.4f}" if not np.isnan(cv) else "n/a"
            print(f"{d:6d} | {r2:8.4f} | {rmse:8.4f} | {cv_str}{marker}")
        print()
        print(f"Suggested regression: degree {best[0]} "
              f"(LOOCV RMSE={best[4]:.4f})" if not np.isnan(best[4]) else
              f"Suggested regression: degree {best[0]} (RMSE={best[3]:.4f})")
        print("Coefficients (c0 + c1*x + ...): " + ", ".join(f"{c:.12g}" for c in best[1]))
        print()

    m = len(y_keys)
    fig, axes = plt.subplots(m, 1, figsize=(9, 3 * m), sharex=True)
    if m == 1:
        axes = [axes]
    cmap = plt.get_cmap("tab10")
    x_line = np.linspace(xs.min(), xs.max(), 400)

    for ax, y_key in zip(axes, y_keys):
        ys = all_results[y_key][0]
        results = all_results[y_key][1]
        ax.scatter(xs, ys, color="black", zorder=5, label="data", s=18)
        for idx, (d, coeffs, r2, rmse, cv) in enumerate(results):
            y_line = np.polyval(coeffs[::-1], x_line)
            ax.plot(x_line, y_line, color=cmap(idx % 10), label=f"deg {d} (R^2={r2:.3f})")
        ax.set_ylabel(y_key)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best", fontsize=7)
    axes[-1].set_xlabel(args.x_key)
    fig.suptitle(f"Polynomial regressions ({args.x_key} -> {', '.join(y_keys)})")
    fig.tight_layout(rect=[0, 0.03, 1, 0.95])

    out_path = args.plot_output
    if not os.path.isabs(out_path):
        out_path = os.path.join(os.path.dirname(os.path.abspath(path)) or ".", out_path)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"Plot saved to: {out_path}")


if __name__ == "__main__":
    main()
