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
| `fault_injection_motor_limits_params.c` | Motor-Stabilitätsgrenzen `FI_MST_*` (Einzelmotor / alle Motoren) und Schalter `FI_MST_EN` |
| `scripts/sicherheitskonzept/` | Gazebo-Testreihe (`sicherheitskonzept_gazebo_test.py`) und Auswertung (`auswertung_sicherheitskonzept.py`) |
| `src/lib/fault_injection/SafetyMonitor.*` | Logik von Block 3 bis 5 und der Abbruch-Ebene |
| `src/lib/fault_injection/SafetyMonitorTest.cpp` | Unit-Tests der Logik |
| `FaultInjection.cpp` | Anbindung an uORB, Moduswechsel, Force-Disarm, Befehl `check` |
| `msg/FaultInjectionState.msg` | neue Felder `safety_phase`, `safety_locked`, `safety_triggers`, `safety_abort` |

## Ablauf und Umsetzung

| Block | Umsetzung |
|---|---|
| 1 Vorbereiten | `params/sicherheitskonzept.params` in QGC laden, dann in der MAVLink-Konsole `fault_injection check` (prüft Regeln wie „Wächter-Winkel < Kill-Winkel“, RC-Override in Offboard, keine Rückkehr bei RC-Verlust) |
| 2 Fehler starten | Wertgrenzen und `FI_DUR_MAX`. Motor: zusätzlich Stabilitätsgrenzen `FI_MST_*` aus der Gazebo-Reihe (14./15.12.), getrennt für einen Motor und alle Motoren; jenseits der Grenze nur Warnung (`FI_MST_EN = 0`, Ausprobieren) oder Ablehnung (`FI_MST_EN = 1`). Nach einem Auslöser werden neue Fehler abgelehnt (`RESULT_REJECTED_LOCKED`) |
| 3 Überwachen | **Reset-Knopf** (`FI_RST_AUX`, steigende Flanke). **Lage-Wächter**: Neigung `FI_SAF_TILT`, Lagefehler Soll/Ist (nur Roll/Nick) `FI_SAF_ATT_ERR`, Ratenfehler `FI_SAF_RATE_ERR`, Geschwindigkeit aus rohem GPS `FI_SAF_VEL_MAX`, Sinkrate aus rohem GPS `FI_SAF_VZ_MAX` (Schubverlust aller Motoren), Neigung aus dem Referenz-EKF (zweite IMU) `FI_SAF_REF_TILT`, jeweils länger als `FI_SAF_TRIG_T`. **PX4**: Failsafe oder Failure Detector, RC-Verlust (`FI_SAF_FS`), Batteriewarnung (`FI_SAF_BAT`), Sticks in Offboard/Auto (`FI_SAF_STICK`) |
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
  aufintegrierte Lagefehler bleibt in der EKF2-Schätzung. Die Lageregelung folgt der
  falschen Schätzung, die Drohne kann nach dem Löschen trotzdem abstürzen. Das betrifft
  nur Sensorfehler (IMU, ähnlich GPS), nicht Motor- oder Batteriefehler.
  Dazu kommt: Der EKF hat einen Teil des eingespielten Bias als Gyro-Bias-Schätzung
  gelernt. Nach dem Löschen wirkt das wie ein Bias in die Gegenrichtung.
  Gegenmaßnahmen:
  1. Wertgrenze `FI_GYR_BIAS_MAX` klein halten (wichtigste Sicherung).
  2. **Referenz-EKF (zweite IMU)**: Mit `EKF2_MULTI_IMU = 2` und `SENS_IMU_MODE = 0` läuft
     ein EKF2 pro IMU. Der Fehler wirkt nur auf eine IMU, der EKF auf der anderen zeigt die
     echte Lage (SIH: ±2° zur wahren Lage). `FI_SAF_REF_TILT` löst darauf aus, der Kill
     `FI_ABT_TILT` nutzt diese Neigung ebenfalls. Die Selector-Parameter `EKF2_SEL_*` werden
     hochgesetzt, damit PX4 nicht selbst auf den sauberen EKF umschaltet (sonst wirkt der
     Fehler anders als in Gazebo).
  3. **EKF2-Reparatur beim Löschen** (`FI_SAF_EKF_TILT`, nur der EKF auf der fehlerhaften
     IMU): Gyro-Bias-Schätzung auf den Wert vor dem Fehler, Lage vom Referenz-EKF übernehmen
     (falls vorhanden), Neigungs-Unsicherheit anheben.
  4. Früh auslösen: `FI_SAF_VEL_MAX = 1.0` für Schwebeversuche (greift auch ohne zweite IMU).

  SIH-Tests, Gyro-Bias um x, `-d 10`, maximale wahre Neigung:

  | Aufbau | Bias | Auslöser nach | max. Neigung | Ergebnis |
  |---|---|---|---|---|
  | 1 IMU, `VEL_MAX` 3, ohne EKF-Reparatur | 0,08 | 4,2 s | 68–71° | bleibt schief / Absturz |
  | 1 IMU, `VEL_MAX` 1, ohne EKF-Reparatur | 0,08 | 2,4 s | 59–61° | knapp gefangen |
  | 1 IMU, `VEL_MAX` 1, EKF-Neigungs-Unsicherheit | 0,08 | 2,4 s | 35–36° | stabil |
  | 2 IMUs, `REF_TILT` 12, volle Reparatur | 0,08 | 2,0–2,5 s | 14–23° | stabil |
  | 2 IMUs, `REF_TILT` 8, volle Reparatur | 0,08 | 1,2–2,2 s | 8–23° | stabil |
  | 2 IMUs, `REF_TILT` 12, volle Reparatur | 0,025 | 8,7 s | 18° (Bremsen in Hold) | stabil |
  | 2 IMUs, `REF_TILT` 12, **ohne** Reparatur | 0,025 | 9,8 s | 55° | fast Absturz |
  | Fehler auf allen IMUs, `VEL_MAX` 1 | 0,08 | 2,4–2,5 s | 22–31° | stabil |

  Hinweis: Die SIH-Drohne reagiert empfindlicher als das Gazebo-x500-Modell. Bei 0,025
  erreicht sie nach etwa 8 s echte 12–16° Neigung, der Referenz-Wächter löst dann zu Recht
  aus. In Gazebo (v4) war 0,025 deutlich stabil.

- **Mehrere IMUs und Multi-EKF**: Der Fehler muss auf die IMU gegeben werden, die der
  Haupt-EKF nutzt (`ekf2 status`, Stern-Markierung), sonst hat er keine Wirkung. Bei einem
  Fehler auf allen IMUs gibt es keinen Referenz-EKF, dann gelten nur die übrigen Wächter.

## Test

Unit-Tests (ohne PX4-Build):

```
cd src/lib/fault_injection
g++ -std=c++17 -I. SafetyMonitor.cpp SafetyMonitorTest.cpp -lgtest -lgtest_main -pthread -o /tmp/smtest && /tmp/smtest
```

SITL ohne Gazebo (SIH-Quadrocopter). Für den Referenz-EKF eine zweite simulierte IMU
einschalten (Neustart nötig): `SIH_IMU2 1`, `CAL_ACC1_ID 1311244`, `CAL_GYRO1_ID 1311244`
und die Multi-EKF-Parameter aus `params/sicherheitskonzept.params`.

```
make px4_sitl sihsim_quadx
param set SYS_FAILURE_EN 1
fault_injection check
commander takeoff
fault_injection imu gyro-bias 0 0.03 0 0 -d 10   # mit FI_SAF_TILT 3: Auslöser, Löschen, Hold, ruhig
fault_injection status
```

Geprüft am 14.12.2026 in SIH: Auslöser Neigung und Geschwindigkeit, Löschen, Moduswechsel
(ohne RC Hold), Ruhe-Erkennung, Sperre bis Disarm, Kill bei Neigung. Mit einer IMU kein
Fehlalarm bei 0,025 rad/s für 10 s. Referenz-EKF mit zweiter SIH-IMU, EKF2-Reparatur und
Fehler auf allen IMUs: siehe Tabelle oben.
