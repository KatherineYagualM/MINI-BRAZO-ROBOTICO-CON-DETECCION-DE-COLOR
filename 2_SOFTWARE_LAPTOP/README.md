# Laptop interface (48x48)

`interfaz_web_48x48_FINAL.py` is the interface used for the final reviewer evaluation.
It communicates with the arm controller and the dedicated FOMO ESP32, acquires the USB-camera frame on the host, sends the 48x48 RGB input to the inference ESP32, and records FOMO/fallback evidence.

Install Python dependencies with:

```bash
python -m pip install -r requirements.txt
```

Serial ports and camera index are machine-specific and may need adjustment before reproduction.
