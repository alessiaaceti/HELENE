# HELENE – Validazione in simulazione del force-guided screw insertion

**Ambito.** Tutti i numeri vengono dalla simulazione Ignition Gazebo 6.16 (DART, contatto rigido, punta piatta). Descrivono il comportamento del controller in questo modello, **non** dimostrano nulla sull'hardware reale. Nessun dato sintetico è stato usato come sperimentale.

## 1. Metodologia
- Controller invariato (branch `ros2-force-insertion`, commit 227b561). Nessuna modifica per migliorare i risultati.
- 131 trial automatici, ciascuno con: sollevamento verticale, IK verso la posa di partenza, attesa a riposo, processo nodo nuovo con YAML dei parametri, registrazione a 500 Hz, watchdog (profondità 12 mm, forza 30 N, tempo 150 s), classificazione automatica (SUCCESS / FAILURE / ABORTED / INVALID).
- SUCCESS = stato DONE, profondità ≥ 3.5 mm, punta dentro il foro. INVALID (esclusi, rieseguiti): campioni < 50, RTF < 0.9, errore posa iniziale > 0.5 mm, buchi dati > 0.3 s, errore harness. Finali: 0 INVALID; RTF min 0.93; errore posa max 0.107 mm.
- Piastra 30×30×5 cm con foro quadro 10 mm (smusso 2 mm), utensile cilindro r = 4 mm → gioco 1 mm per lato.
- Campioni piccoli (n = 3–5 per configurazione, 10 per A): intervalli di confidenza ampi (10/10 → limite inferiore Wilson 95 % ≈ 72 %).
- Dati completi: `results.csv`, per trial `_result.json`, `_trace.csv`, `_node.log`, `_params.yaml`.

## 2. Risultati
| Cat. | SUCCESS | FAILURE | ABORTED |
|---|---|---|---|
| A ripetibilità | 10 | 0 | 0 |
| B disallineamento (altezza nota) | 18 | 52 | 0 |
| B2 (altezza ignota, spirale) | 0 | 9 | 0 |
| C ritardo sensore | 18 | 0 | 0 |
| D rigidezza sensore | 12 | 0 | 0 |
| E guasti | 0 | 6 | 6 |

### A. Ripetibilità (offset 2.0 mm X + 1.5 mm Y)
10/10 SUCCESS. Tempo 26.3 ± 0.6 s, forza max 1.60 ± 0.04 N, media 1.09 ± 0.01 N, profondità 4.02 ± 0.02 mm. Sequenza identica `TARE>APPROACH>INSERT>DONE`.

### B. Tolleranza al disallineamento
| Asse | Offset mm | Successo | Inserito fisicamente | Note |
|---|---|---|---|---|
| – | 0 | 0/10 | no | utensile cade nel foro, stop dal watchdog a 12 mm |
| X | 1 | 3/5 | 3/5 | 2/5 cadute nel foro |
| X | 2 | 5/5 | 5/5 | |
| X | 3 | 5/5 | 5/5 | forza max ≈ 5.3 N |
| X | 5 | 0/5 | 0/5 | bloccato a ≈ 2 mm |
| X | 8, 11.5 | 0/5 | no | "no hole found within r=4.0 mm" |
| Y | 1 | 0/5 | no | tutte cadute nel foro |
| Y | 2 | 5/5 | 5/5 | |
| Y | 3 | 0/5 | 4/5 | inserito 3.4–4.0 mm ma il controller va in timeout ("insertion stuck") |
| Y | 5, 8, 11.5 | 0/5 | no | |
| X (B2, altezza ignota) | 5, 8, 11.5 | 0/9 | 1/3 a 5 mm | |

Intervallo di cattura pratico ≈ 2–3 mm. Asimmetria X/Y a 3 mm da approfondire. Dalla posa piatta la ricerca a spirale non ha mai trovato il foro a ≥ 5 mm.

### C. Ritardo sensore (0–200 ms)
18/18 SUCCESS. Il sovraccarico di forza dopo il contatto cresce con il ritardo: 1.60 (0 ms), 1.75 (20), 2.00 (50), 2.39 (100), 2.91 (150), 3.34 N (200). Tempo totale ≈ 25 s invariato. Nessuna oscillazione né instabilità fino a 200 ms in questa geometria (forze < 15 N).

### D. Rigidezza
Sensore 5/20/80/200 N/mm: 12/12 SUCCESS, forza max 1.42/1.64/2.00/2.18 N. La rigidezza del contatto è rigida e non variabile in questo mondo: **non testata**.

### E. Sicurezza e guasti
| Test | Atteso | Esito |
|---|---|---|
| E1 segnale perso | ABORTED | ABORTED "force sensor timeout" (2/2) ✔ |
| E2 spike +25 N | ABORTED | ABORTED |F|=17.4 N > 15 N (2/2) ✔ |
| E3 abort_force 1 N | ABORTED | ABORTED (2/2) ✔ |
| E4 raggio spirale 1.5 mm | FAILURE | FAILURE "no hole found" (2/2) ✔ |
| E5 spike laterale + timeout 6 s | FAILURE | FAILURE "insertion stuck" (2/2) ✔ |
| E6 NaN sul sensore (0.5 s) | ABORTED | **non intercettato**: il robot scende fino a −12 mm, ≈ 10 N (2/2 ✘) |

## 3. Analisi dei fallimenti
- 17 "UNSAFE: tool went deeper than allowed": APPROACH non ha limite di corsa né timeout; con offset ≤ 1 mm l'utensile cade nel foro senza contatto e continua a scendere.
- 19+2 "no hole found": ricerca esaurita (raggio 4 mm di default), comportamento atteso per offset ≥ 8 mm.
- Vari "insertion stuck at depth ~2 mm": punta incastrata sullo smusso/bordo (offset 5 mm).
- NaN non gestito (anche test unitario C++ conferma).

## 4. Limiti
Solo simulazione; contatto DART rigido; punta piatta; geometria singola; n piccoli; Gazebo 6.16 qui contro 6.18 sul tuo sistema; segni del sensore reale non verificati (in sim (1,1,1), default nodo (−1,−1,+1)); rigidezza del contatto non variata; categoria "inserito fisicamente" è una misura post-hoc (profondità 3.5–6 mm, punta entro 5 mm dal foro).

## 5. Conclusioni (solo in simulazione)
1. Con allineamento 2–3 mm il controller inserisce con successo e ripetibilità elevata (A 10/10, forza < 2 N).
2. Il ritardo del sensore fino a 200 ms non rompe l'anello, aumenta il picco di forza (+1.7 N).
3. Rilevati due difetti da correggere prima di qualsiasi prova su hardware: discesa APPROACH illimitata e NaN non gestiti.
4. Il range di cattura (~±2–3 mm) è inferiore al gioco geometrico a cui la ricerca a spirale dovrebbe sopperire; la spirale da posizione piatta non funziona in questa configurazione.
5. Per trasferire a HW servono rosbag/CSV reali (a riposo e durante una spinta) per segni, offset e rumore del sensore.

Tabelle complete: `report_tables.md`. Grafici: `fig_*.png`.
