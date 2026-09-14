# Arduino dependencies

Included locally:
- `Biomecanica_inferencing`: exact Edge Impulse Arduino library export v1.0.3, INT8, 48x48.
- `ESP32Servo`: copy recovered from the project machine/library backup.

Not vendored in the recovered project tree:
- `Bluepad32` / ESP32 + Bluepad32 Arduino board package used by `robot_xbox_ia.ino`.
  Install it through the Ricardo Quesada ESP32/Bluepad32 Arduino board package before compiling the arm firmware.
  The exact installed Bluepad32 package version was not recoverable from the supplied project archives, so this repository does not invent one.
