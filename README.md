# ESP32 robotic arm with 48x48 INT8 FOMO color detection

This repository is the cleaned reproducibility tree for the deployed robotic-arm system used in the IDEAL2026 revision.

## Active system only

The active reproduction path uses **Edge Impulse FOMO INT8 at 48x48**. Prior 96x96 experiments and the older Edge Impulse 1.0.1 export are intentionally not part of the active tree.

## Repository map

1. `1_FIRMWARE_ESP32/`
   - `ESP32_1_BRAZO_XBOX/`: arm + Xbox/Bluetooth controller firmware.
   - `ESP32_2_FOMO_48x48/`: deployed 48x48 FOMO inference firmware.
   - `ESP32_2_FOMO_48x48_TIMING_REVIEWER/`: same inference path instrumented for isolated `run_classifier()` timing during the reviewer evaluation.
2. `2_SOFTWARE_LAPTOP/`: final Windows web interface and Python dependencies.
3. `3_MODELO_IA_EDGE_IMPULSE_48x48/`: exact Edge Impulse Arduino export v1.0.3, INT8, 48x48.
4. `4_DATASET_ENTRENAMIENTO/`: synthetic dataset generator and generated dataset archive.
5. `5_IMAGENES_CALIBRACION/`: zone/workspace calibration evidence.
6. `6_IMAGENES_ESCENARIO/`: captured workspace/background images.
7. `7_LIBRERIAS_REPRODUCIBILIDAD/`: recovered Arduino libraries used/required by the system.
8. `8_EVIDENCIA_REAL_PRE_INFERENCIA_48x48/`: 12 earlier real-world checks; qualitative, not part of N=48.
9. `9_EVALUACION_REAL_REVISOR_R4_N48/`: frozen formal N=48 real-world reviewer evaluation and all saved evidence.
10. `10_DOCUMENTACION_REPRODUCIBILIDAD/`: scope notes for the paper/repository freeze.

## Real evaluation data

The formal N=48 reviewer dataset is intentionally included in GitHub because it is small enough and materially improves reproducibility. The raw trial evidence is preserved, not just summary metrics.

To recompute the main reviewer metrics:

```bash
python 9_EVALUACION_REAL_REVISOR_R4_N48/analysis/analyze_real_eval.py
```

## Important provenance note

The historical 60-trial physical pick-and-place result in the paper is a separate earlier experiment. It must not be pooled with the new N=48 reviewer dataset.

## Dependencies

See `7_LIBRERIAS_REPRODUCIBILIDAD/README.md` and `2_SOFTWARE_LAPTOP/requirements.txt`.
