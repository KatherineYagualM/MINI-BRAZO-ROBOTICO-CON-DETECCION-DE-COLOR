from pathlib import Path
import csv, statistics

ROOT = Path(__file__).resolve().parents[1]
CSV = ROOT / "dataset_formal" / "results_48_FINAL.csv"

with CSV.open("r", encoding="utf-8", newline="") as f:
    rows = list(csv.DictReader(f))

assert len(rows) == 48, len(rows)
assert [r["trial_id"] for r in rows] == [f"T{i:03d}" for i in range(1,49)]

positive = [r for r in rows if r["scene_type"] == "POSITIVE"]
negative = [r for r in rows if r["scene_type"] in {"EMPTY", "DISTRACTOR"}]

def ones(field, data=rows):
    return sum(str(r.get(field, "")).strip() == "1" for r in data)

times = [float(r["fomo_inference_ms"]) for r in rows if r.get("fomo_inference_ms")]

print(f"N={len(rows)}")
print(f"POSITIVE={len(positive)} EMPTY={sum(r['scene_type']=='EMPTY' for r in rows)} DISTRACTOR={sum(r['scene_type']=='DISTRACTOR' for r in rows)}")
print(f"FOMO-only correctness: {ones('fomo_only_correct')}/{len(rows)} = {ones('fomo_only_correct')/len(rows)*100:.2f}%")
print(f"System correctness: {ones('system_correct')}/{len(rows)} = {ones('system_correct')/len(rows)*100:.2f}%")
print(f"Positive class detection: {ones('fomo_class_correct', positive)}/{len(positive)} = {ones('fomo_class_correct', positive)/len(positive)*100:.2f}%")
print(f"Positive class+zone: {ones('fomo_zone_correct', positive)}/{len(positive)} = {ones('fomo_zone_correct', positive)/len(positive)*100:.2f}%")
print(f"Negative rejection (FOMO-only): {sum(str(r['fomo_only_correct']).strip()=='1' for r in negative)}/{len(negative)} = {sum(str(r['fomo_only_correct']).strip()=='1' for r in negative)/len(negative)*100:.2f}%")
print(f"Inference mean={statistics.mean(times):.3f} ms median={statistics.median(times):.3f} ms range={min(times):.3f}-{max(times):.3f} ms")
