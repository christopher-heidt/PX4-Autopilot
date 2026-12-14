# Sicherheitskonzept für Flugversuche mit Fehlerinjektion

Umsetzung des Schaubilds „Ablauf beim Flugversuch“ im Modul `fault_injection`.
Die Logik steckt in `src/lib/fault_injection/SafetyMonitor.{hpp,cpp}` (ohne uORB,
mit Unit-Tests). Das Modul liest die Topics, ruft den Monitor alle 20 ms auf und
führt dessen Ausgabe aus.

## Dateien

| Datei | Inhalt |
|---|---|
| `params/sicherheitskonzept.params` | **Alle Werte für den Flugversuch an einer Stelle**: Fehlergrenzen (`FI_*`), Sicherheitskonzept (`FI_SAF_*`, `FI_ABT_*`) und die PX4-Parameter, auf die das Konzept baut. Platzhalter (`TODO`) für die Motor- und GPS-Grenzen. |
| `fault_injection_safety_params.c` | Definition der neuen Parameter `FI_SAF_*`, `FI_RST_AUX`, `FI_ABT_*` |
| `src/lib/fault_injection/SafetyMonitor.*` | Logik von Block 3 bis 5 und der Abbruch-Ebene |
| `src/lib/fault_injection/SafetyMonitorTest.cpp` | Unit-Tests der Logik |
| `FaultInjection.cpp` | Anbindung an uORB, Moduswechsel, Force-Disarm, Befehl `check` |
| `msg/FaultInjectionState.msg` | neue Felder `safety_phase`, `safety_locked`, `safety_triggers`, `safety_abort` |

## Ablauf und Umsetzung

| Block | Umsetzung |
|---|---|
| 1 Vorbereiten | `params/sicherheitskonzept.params` in QGC laden, dann in der MAVLink-Konsole `fault_injection check` (prüft Regeln wie „Wächter-Winkel < Kill-Winkel“, RC-Override in Offboard, keine Rückkehr bei RC-Verlust) |
| 2 Fehler starten | unverändert: Wertgrenzen und `FI_DUR_MAX`. Neu: nach einem Auslöser werden neue Fehler abgelehnt (`RESULT_REJECTED_LOCKED`) |
| 3 Überwachen | **Reset-Knopf** (`FI_RST_AUX`, steigende Flanke). **Lage-Wächter**: Neigung `FI_SAF_TILT`, Lagefehler Soll/Ist (nur Roll/Nick) `FI_SAF_ATT_ERR`, Ratenfehler `FI_SAF_RATE_ERR`, Geschwindigkeit aus rohem GPS `FI_SAF_VEL_MAX`, jeweils länger als `FI_SAF_TRIG_T`. **PX4**: Failsafe oder Failure Detector, RC-Verlust (`FI_SAF_FS`), Batteriewarnung (`FI_SAF_BAT`), Sticks in Offboard/Auto (`FI_SAF_STICK`) |
| 4 Reagieren | Jeder Auslöser, während ein Fehler aktiv ist, löscht alle Fehler. Grund steht in der QGC-Meldung und in `fault_injection_state.safety_triggers` |
| 5 Stabilisieren | Moduswechsel nach `FI_SAF_MODE` (Stabilized, ohne RC automatisch Hold). Warten bis ruhig: Lagefehler < `FI_SAF_CALM_ATT` und Drehrate < `FI_SAF_CALM_RATE` für `FI_SAF_CALM_T`, dann Meldung „pilot has control“. Sperre bis Disarm (`FI_SAF_LOCK`) |
| Abbrechen | **Lage zu schräg**: Force-Disarm bei geschätzter Neigung > `FI_ABT_TILT` für `FI_ABT_TILT_T`, im Flug, unabhängig von `FI_SAF_EN`. **RC-Verlust**: PX4 landet (`NAV_RCL_ACT = 3`), das Modul löscht dabei die Fehler. **Notaus** (`FI_ABT_ESTOP`) und **Geofence-Kill** (`FI_ABT_GF`): nur Platzhalter, Teamentscheidung offen. Eingänge `readEmergencyStop()` und `readGeofenceBreach()` liefern immer `false` |

PX4-Bedingungen (Failsafe, RC-Verlust, Batterie) lösen nur bei der steigenden Flanke
aus. Ein Zustand, der schon vor dem Fehler bestand (z. B. kein RC in SITL), löscht also
nicht jeden neuen Fehler sofort.

## Wichtige Hinweise

- **Simulationsreihen bis zum Absturz** (z. B. v3/v4 Gyro-Grenze): `FI_SAF_EN = 0` und
  `FI_ABT_TILT = 0` setzen, sonst werden die Fehler vorher gelöscht bzw. die Motoren
  abgeschaltet.
- **Geschätzte Lage**: Alle Lage-Prüfungen und der Kill nutzen die geschätzte Lage. Ein
  IMU-Fehler verfälscht sie (Simulation: bis 16° zu wenig). Beim IMU-Fehler bleibt die
  Wertgrenze `FI_GYR_BIAS_MAX` die wichtigste Sicherung.
- **Löschen eines Gyro-Bias heilt die Lageschätzung nicht sofort**: Der bis dahin
  aufintegrierte Lagefehler bleibt, bis der EKF ihn über Beschleunigung und GPS
  korrigiert hat. Im SIH-Test mit 0,08 rad/s wurde der Fehler nach 4,6 s gelöscht, die
  Drohne ist danach trotzdem abgestürzt. Deshalb: früh auslösen, Wertgrenze klein halten.

## Test

Unit-Tests (ohne PX4-Build):

```
cd src/lib/fault_injection
g++ -std=c++17 -I. SafetyMonitor.cpp SafetyMonitorTest.cpp -lgtest -lgtest_main -pthread -o /tmp/smtest && /tmp/smtest
```

SITL ohne Gazebo (SIH-Quadrocopter):

```
make px4_sitl sihsim_quadx
param set SYS_FAILURE_EN 1
fault_injection check
commander takeoff
fault_injection imu gyro-bias 0 0.03 0 0 -d 10   # mit FI_SAF_TILT 3: Auslöser, Löschen, Hold, ruhig
fault_injection status
```

Geprüft am 14.12.2026 in SIH: Auslöser Neigung und Geschwindigkeit, Löschen, Moduswechsel
(ohne RC Hold), Ruhe-Erkennung, Sperre bis Disarm, Kill bei Neigung, kein Fehlalarm bei
0,025 rad/s für 10 s.
