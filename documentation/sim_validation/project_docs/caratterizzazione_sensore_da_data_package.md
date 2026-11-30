# Caratterizzazione sensore di forza HELENE dal data package (2026-11-11)

Cartella analizzata (sola lettura): `~/helene_data_package_20261111_010755`
Contenuto: README.txt, 13 CSV, 17 rosbag ROS 2 (sqlite3), 13 script Python, 3 foto.
Tutte le cifre qui sotto sono calcolate da me leggendo direttamente i .db3; nulla è stato modificato né rieseguito sul robot.

## 1. Esito per i requisiti del coordinatore

| Requisito | Presente? | Dato |
|---|---|---|
| Rigidezza reale sensore (N/mm, soglia ≲ 7.5) | **NO** | nessuna curva forza-spostamento, nessuna prova con spostamento imposto/noto |
| Lunghezza utensile | **NO** | nessun TCP/utensile nel tf; foto mostrano solo un'impugnatura, non un peg/vite |
| Rumore a riposo | **SÌ (misurato)** | vedi §3 |
| Offset / deriva | **SÌ (misurato, parziale)** | vedi §3 |
| Costante/valore bloccato | parziale | run massimi di valori identici misurati, §3 |
| Contatore micro-ROS | **NO** | `/raw_meas_vector` è un Vector3 senza contatore; nessun topic diagnostico |
| Joint effort | **NO** | `/joint_states` ha `effort = NaN` in tutti i bag |
| Forza a contatto con superficie | **NO** | forza massima mai vista 3.95 N; mai contatto con superficie rigida; abort sim era 15 N |

## 2. Cosa c'è (file, topic, metodo)

- **Rosbag reali** `rosbags/*/` (17). Topic: `/force_torque_sensor` (WrenchStamped), `/raw_meas_vector` (Vector3, solo in 7 bag), `/servo_node/delta_twist_cmds` (TwistStamped, ~100 Hz), `/joint_states` (100 Hz), `/tf`. Il sensore è arrivato via micro-ROS a ~35–50 Hz (periodo 20–27 ms, max 34 ms, nessun buco).
- **Metodo di acquisizione:** prove di *hand guiding*: una persona spinge l'impugnatura (foto `images/…876/877/878.jpg`: telaio bianco stampato 3D con 4 celle e pomello a leva montato sul polso) lungo ±X, ±Y, ±Z, mentre Servo muove il robot. Sono i dati "baseline_*", "X/Y/Z_pos/neg/positive_*", "sensor_noise_01", "test_z_01".
- **CSV** `csv/` (13): derivati dai bag con `export_trial.py` (forza "sample and hold", tempi assoluti, celle vuote) o `export_trial_clean.py` (interpolati sul tempo di Servo, tempo relativo). README avverte che non tutti i CSV hanno la stessa elaborazione. Colonne: time, Fx,Fy,Fz [N], Vx,Vy,Vz [m/s] (velocità COMANDATA, non misurata).
- **Calibrazione/unità:** `/raw_meas_vector` = `/force_torque_sensor` × 1000 (rapporto 1000 nei bag che hanno entrambi; es. raw (15,-24,98) → (0.015,-0.024,0.098) N). Quindi il raw è in mN o in unità già scalate. **Non c'è nessun file di calibrazione** (matrice, offset, tara): non si sa come si passi da conteggi grezzi a N. Coppie sempre 0.
- **Risoluzione:** passo minimo 1 mN (quantizzazione visibile).
- **Cinematica:** `/tf` contiene solo `base_link→axis_0…axis_5` (offset fissi 0.02/0.145, −0.2, 0.177 m). Nessun frame utensile/sensore. Joint position disponibili (q1–q6), velocità 0, effort NaN.

## 3. Rumore, offset, deriva (misure reali, robot fermo o quasi)

Bag a riposo: `sensor_noise_01` (solo sensore, 54 s), `baseline_clean` (37 s), `baseline_final_02` (50 s, Vmax cmd 0.013 m/s), `baseline_final_clean` (51 s), `baseline_final` (17 s, Vmax 0.014 m/s).

| Bag | std [mN] x/y/z | picco-picco [mN] | media [mN] | pendenza [mN/s] | variazione medie su blocchi 5 s [mN] |
|---|---|---|---|---|---|
| sensor_noise_01 | 85 / 98 / 101 | 349 / 321 / 416 | 52 / 5 / 79 | −4.8 / −5.0 / −5.0 | 237 / 267 / 306 |
| baseline_clean | 23 / 17 / 41 | 103 / 63 / 142 | 14 / −9 / 17 | −1.0 / −0.7 / 2.5 | 52 / 42 / 116 |
| baseline_final_02 | 37 / 45 / 95 | 117 / 142 / 300 | 42 / 37 / −24 | −2.0 / −2.2 / 5.9 | 100 / 122 / 272 |
| baseline_final_clean | 102 / 39 / 89 | 345 / 166 / 361 | −68 / −5 / 5 | −5.1 / −0.3 / −3.4 | 287 / 130 / 297 |
| baseline_final | 186 / 24 / 76 | 542 / 95 / 242 | −224 / −41 / −42 | −32.6 / 3.9 / −13.6 | 450 / 26 / 184 |

Lettura:
- Rumore a riposo 17–100 mN (1σ); il più basso dopo tara (`baseline_clean`), nessuna ripetibilità fra sessioni.
- Offset fra sessioni fino a ±0.22 N; deriva fino a ~5 mN/s (33 mN/s in `baseline_final`, dove il robot si muoveva). Su 5 s le medie vagano di 0.04–0.45 N: **la deriva è dello stesso ordine di un livello di soglia piccolo**.
- Valori identici consecutivi su tutti e tre gli assi: 21–50 % dei campioni nei bag a riposo (quantizzazione + dato ripetuto). Run massimo di valore costante su un singolo asse: 10–37 campioni (≈0.3–0.9 s). Quindi un "sensore bloccato su un valore" si distingue dal rumore solo con finestre ≳ 1–2 s e su tutti gli assi insieme; non c'è margine per rilevarlo in pochi cicli.
- Un sensore "cieco" che pubblica 0.000 N costante sarebbe distinguibile dal rumore reale (std ≥ 17 mN, quantum 1 mN) ma i dati non contengono un caso di sensore cieco per verificare il rilevatore.

## 4. Forza massima e trial dinamici (misure reali, hand guiding)

Forza massima per asse nelle prove: 0.7–3.95 N (Z_positive_02 Fx 3.95 N, test_z_01 3.86 N). Nessuna prova arriva ai 15 N dell'abort simulato né a un contatto con superficie. Gli spostamenti sono comandati da una persona, quindi non esiste una relazione forza ↔ deflessione del sensore: lo spostamento del robot (joint_states / tf) è il movimento di tutto il robot, non la deformazione del sensore, e la velocità nei CSV è quella comandata.

## 5. Incertezze e dati mancanti

- Stiffness: nessun dato. Il solo valore disponibile resta quello simulato (20 N/mm), non verificato. Non si può neppure stimare in modo indiretto da questi dati.
- Lunghezza utensile / TCP e offset sensore→punta: assenti (tf si ferma a `axis_5`; il sensore montato è un'impugnatura, non l'effettore finale peg-in-hole).
- Calibrazione sensore (conteggi→N, tara, matrice di cross-talk): assente; si sa solo che raw = forza × 1000.
- Timestamp: `header.stamp` del sensore coincide con il tempo del nodo ROS (non verificabile se timbrato sull'MCU), non c'è sequenza/contatore per rilevare messaggi persi.
- Il rate del sensore varia fra bag (35–50 Hz) senza motivo documentato.
- Condizioni ambientali (temperatura, creep dopo carico prolungato) non registrate; nessuna prova di carico mantenuto per misurare creep.
- Alcuni CSV hanno forza vuota o assi scambiati rispetto ai nomi (es. `Y_axis_01.csv` vs `Y_positive_01.csv` con Fx/Fz permutate): verificare prima di usarli.

## 6. Conclusione

**No: le informazioni sono insufficienti per progettare la protezione geometrica contro il sensore cieco.** Mancano i due dati decisivi: rigidezza reale (serve ≲ 7.5 N/mm) e lunghezza utensile/TCP. Del controllo indipendente dalla forza abbiamo solo rumore a riposo e valori costanti (utilizzabili per un rilevatore "valore bloccato" con finestra ≳ 1–2 s), mentre contatore micro-ROS e joint effort non esistono nei dati.

Per chiudere i buchi servono misure nuove (non eseguite qui): (1) prova di compressione con spostamento noto (comparatore/asse macchina) fino ≥ 15 N, andata e ritorno, con tenuta 30–60 s per il creep; (2) misura fisica di lunghezza utensile e offset sensore-punta; (3) registrare a riposo ≥ 10 min con contatore/timestamp MCU nel topic; (4) salvare la calibrazione conteggi→N.
