# Assunzioni della simulazione (tesi: controllo in forza per peg-in-hole con sensori 3D-printed)

Direzione di lavoro: sviluppare tutto il percorso in simulazione, idealizzando i dati hardware mancanti. Questo
file è l'**unico** elenco dei valori idealizzati: quando arriva il dato reale si cambia qui e nel punto indicato.
Stato: MISURATO = dai bag/CSV reali (data package 2026-11-11); ASSUNTO = scelto da me, nessun dato.

| # | Grandezza | Valore in sim | Stato | Dove si cambia | Dato reale che serve |
|---|---|---|---|---|---|
| 1 | Rigidezza sensore (3 assi) | 20 N/mm, smorzamento 70 % | ASSUNTO (campagna usava 20; soglia di stabilità anelli ≲ 7.5) | `sensor_stiffness:=20000` (launch) | prova di compressione con spostamento noto fino ≥ 15 N, andata/ritorno |
| 2 | Rumore a riposo | σ = 50 mN (range 17–100) | MISURATO | `sensor_noise:=` (launch), `noise_std` in `sim_force_sensor.py` | registrazione ≥ 10 min a riposo dopo tara |
| 3 | Offset di sessione | uniforme ±0.22 N per asse | MISURATO | `offset_max` | idem |
| 4 | Deriva | pendenza N(0, 3 mN/s) limitata a ±5 mN/s, riestratta ogni 20 s | MISURATO (ampiezza) / ASSUNTO (periodo) | `drift_slope_*` | stesso test, più lungo |
| 5 | Frequenza e jitter | periodo U(20, 27) ms (37–50 Hz) | MISURATO | `period_min/max` | contatore MCU nel topic |
| 6 | Quantizzazione | 1 mN | MISURATO | `quantum` | – |
| 7 | Segno assi sensore | teleop: (−1, −1, +1); inserimento in sim (+1, +1, +1) | MISURATO per teleop, NON verificato per inserimento | `sensor_sign_*` | spinta con dito sulla punta |
| 8 | Ritardo catena sensore | 0 s (campagna: 0–200 ms ok) | ASSUNTO | `sensor_chain_delay:=` | timestamp MCU vs ricezione |
| 9 | Calibrazione conteggi→N | già in N; raw = N × 1000 | MISURATO (rapporto), matrice/cross-talk ASSENTE: assunta identità | `raw_meas_to_wrench scale_factor` | file di calibrazione |
| 10 | Creep del sensore | non ancora modellato (M4): Kelvin–Voigt/Prony, ampiezza e τ da assumere | ASSUNTO | (M4) | carico mantenuto 30–60 s |
| 11 | Lunghezza utensile / offset sensore→punta | `tool_tip_offset_z` = 0.06 m, cilindro r = 4 mm | ASSUNTO | `tool_tip_offset_z` | misura fisica |
| 12 | Rampe TMC e limiti giunto | limiti URDF/MoveIt (max_velocity 5 rad/s nel file, gate 0.5 rad/s per giunto, 0.10 m/s lineare); nessuna rampa propria | ASSUNTO | `config/joint_limits.yaml`, parametri del gate | datasheet TMC, AMAX/VMAX reali |
| 13 | Coppia J2/J3 | nessun limite di coppia: i giunti seguono la velocità ideale (ros2_control di Gazebo) | ASSUNTO | – | curva coppia/velocità e carico |
| 14 | Latenza di stop | ~0.1 s (gate 100 Hz, command_timeout 0.1 s) | ASSUNTO | `command_timeout` del gate | misura sul robot |
| 15 | Firmware F2b | non implementato; il gate resta nel loop con `mock_safety_monitor` (heartbeat senza controlli) | SIMULATO | launch `mock_monitor` | firmware reale |
| 16 | Mano dell'operatore | profili 0.4 s smoothstep, tremore 0.05 N a 8 Hz, 1–4 N come nei bag (max 3.95 N) | ASSUNTO | `sim_hand_guiding_demo.py` | bag con spinta misurata |
| 17 | Contatto | rigido (DART) + molla q7; punta piatta | ASSUNTO | mondo SDF | – |
| 18 | Posa di partenza hand-guiding | q = (0, 0.5, 1.0, 0, 1.0, −1.0), spazio libero, non singolare | scelta | `run_handguiding_demo.sh` | – |

## Come usarlo
`sim_sensor:=true` mette `sim_force_sensor.py` tra Gazebo e i controllori: il sensore ideale di Gazebo passa su
`/sim/ft_ideal`, la mano virtuale su `/sim/hand_wrench`, l'uscita realistica è `/force_torque_sensor`.

## Limiti dichiarati
La simulazione non dimostra nulla sull'hardware: i risultati valgono per questi parametri. Ogni riga ASSUNTO è
un punto in cui il risultato può cambiare con il dato vero.
