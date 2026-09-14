# Formal reviewer real-world evaluation (R4, N=48)

This folder contains the final controlled reviewer-driven evaluation and its evidence.

- `dataset_formal/results_48_FINAL.csv`: frozen trial-level results.
- `dataset_formal/trial_protocol_48_FINAL.csv`: prespecified trial order/protocol.
- `dataset_formal/trial_data/T001...T048`: saved full frame, 48x48 FOMO input, processed frame, and JSON/serial evidence.
- `capturas_interfaz_T001_T048/1.png...48.png`: manual UI screenshots collected during the same campaign.
- `analysis/analyze_real_eval.py`: recomputes the high-level metrics from the frozen CSV.

Formal composition: 36 positive, 6 empty, 6 distractor trials.
The historical 60 physical pick-and-place trials reported in the manuscript are a separate earlier experiment and must not be merged with this denominator.

Important: the frozen CSV `pick_done` field has a known parser issue and must not be interpreted as physical pick success without reconstruction from serial logs. Raw evidence is intentionally preserved unchanged.
