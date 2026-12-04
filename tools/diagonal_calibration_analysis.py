"""Plot experimental diagonal sweep profiles; never fit or flash control parameters."""
import argparse
import csv
from pathlib import Path

CHANNELS = ("L0", "R0", "L45", "R45", "L90", "R90")


def read_run(path):
    with path.open(newline="", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError("empty CSV")
    label = tuple(int(rows[0][k]) for k in ("offset_mm", "dir", "repeat"))
    if any(tuple(int(row[k]) for k in ("offset_mm", "dir", "repeat")) != label for row in rows):
        raise ValueError("mixed labels")
    events_path = path.with_suffix(".events.txt")
    events = events_path.read_text(encoding="utf-8") if events_path.exists() else ""
    ends = [line for line in events.splitlines() if "DGC,END," in line]
    end = ends[-1] if ends else ""
    valid = "reason=DONE," in end and ",drops=0," in end
    s = [int(row["s100"]) / 100 for row in rows]
    if any(b < a-2 for a, b in zip(s, s[1:])):
        valid = False
    gap = max((b-a for a,b in zip(s,s[1:])), default=0)
    if min(s)>5 or max(s)<762 or gap>5:
        valid = False
    return label, rows, s, valid, gap


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=Path("logs/spp_runs/calibration/diagonal"))
    p.add_argument("--out", type=Path, default=Path("results/diagonal_calibration"))
    p.add_argument("--raw", action="store_true", help="Plot raw instead of EMA ADC")
    p.add_argument("--include-invalid", action="store_true")
    args = p.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    args.out.mkdir(parents=True, exist_ok=True)
    runs = []
    for path in sorted(args.root.rglob("*.csv")):
        try:
            label, rows, s, valid, gap = read_run(path)
            runs.append((path,label,rows,s,valid,gap))
        except (ValueError, KeyError, OSError) as exc:
            print(f"SKIP {path}: {exc}")
    if not runs:
        p.error("No diagonal sweep CSV found")
    keys = CHANNELS if args.raw else tuple(k.lower() for k in CHANNELS)
    with (args.out/"summary.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["file","offset_mm","direction","repeat","valid","samples","coverage_mm","max_gap_mm",*("peak_"+k for k in keys)])
        for path,label,rows,s,valid,gap in runs:
            w.writerow([str(path),*label,int(valid),len(rows),max(s)-min(s),gap,*(max(int(row[k]) for row in rows) for k in keys)])
    for direction in (0,1):
        selected = [r for r in runs if r[1][1]==direction and (r[4] or args.include_invalid)]
        if not selected:
            continue
        for channel in keys:
            fig, ax = plt.subplots(figsize=(12,4))
            for offset in (-10,-5,0,5,10):
                group = [r for r in selected if r[1][0]==offset]
                if not group:
                    continue
                color = ax._get_lines.get_next_color()
                for i,(path,label,rows,s,valid,gap) in enumerate(group):
                    ax.plot(s,[int(row[channel]) for row in rows], color=color, alpha=.65,
                            linestyle="-" if valid else "--",label=f"{offset:+d} mm" if i==0 else None)
            ax.set(xlabel="Distance from marked start (mm)",ylabel="ADC",title=f"{'Forward' if direction==0 else 'Reverse'} | {channel} | {'Raw' if args.raw else 'EMA'}")
            ax.grid(alpha=.25)
            ax.legend()
            fig.tight_layout()
            fig.savefig(args.out/f"{'forward' if direction==0 else 'reverse'}_{channel}.png",dpi=150)
            plt.close(fig)
    print(f"Runs: {len(runs)}; valid by software checks: {sum(r[4] for r in runs)}. Inspect physical labels independently.")
    print(f"Results: {args.out}")


if __name__ == "__main__":
    main()
