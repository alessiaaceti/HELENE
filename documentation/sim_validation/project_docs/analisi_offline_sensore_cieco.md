# Analisi offline protezione "sensore cieco" (solo dati esistenti)

Dati: `~/helene_data_package_20261111_010755` (lettura diretta dei .db3, nessuna modifica). 17 bag = 890 s totali (14.8 min), di cui solo **208 s (3.5 min) a riposo** (sensor_noise_01, baseline_clean, baseline_final_02, baseline_final_clean, baseline_final). Script: `tools/cdr.py`, `tools/det.py`. Tutti i numeri sotto sono ricavati da me; i casi di guasto sono SINTETICI (iniettati nei dati reali).

## A. Rilevatore "valore bloccato" tarato sui dati reali

Dato reale chiave: la riga con Fx=Fy=Fz=0.000 esatti non compare mai in ~30 000 campioni (0 su tutti i bag). Il rumore su finestre brevi è molto più piccolo del rumore sull'intera registrazione: deviazione standard su 1 s (max sui 3 assi) a riposo: min 0.6, 1° percentile 1.1, mediana 6.1 mN (quantum 1 mN). Quindi "il rumore prova che il sensore è vivo" vale solo su finestre lunghe.

Falsi positivi (frazione di finestre scorrevoli di dati reali segnalate; tutti i bag / solo riposo), criterio: peak-to-peak ≤ soglia su tutti e 3 gli assi:

| Finestra | p2p ≤ 0 mN | ≤ 1 mN | ≤ 2 mN | ≤ 4 mN |
|---|---|---|---|---|
| 0.2 s | 0.02% / 0.07% | 2.4% / 8.1% | 8.6% / 27% | 21% / 56% |
| 0.3 s | 0 / 0 | 0.35% / 1.4% | 3.4% / 12% | 12% / 36% |
| 0.5 s | 0 / 0 | 0.012% / 0.045% | 0.55% / 2.1% | 4.6% / 16% |
| 1.0 s | 0 / 0 | 0 / 0 | 0.017% / 0.068% | 0.63% / 2.4% |

Un rilevatore a varianza (std ≤ soglia) è peggiore: a 1 s e soglia 3 mN dà 21% di falsi a riposo; inutilizzabile.
Limite statistico: 14.8 min di dati ≈ 900 finestre indipendenti da 1 s, quindi "0 falsi" significa solo FPR < ~0.3% (95%); per un tasso per ora di lavoro i dati sono troppo pochi.

Test su casi di sensore cieco sintetici (iniettati in 5 bag di riposo × 20 istanti casuali = 100 prove per cella). Latenza mediana dall'inizio del guasto (e % non rilevati entro 5 s):

| Guasto sintetico | esatto, 0.3 s | p2p≤1, 0.5 s | p2p≤1, 1.0 s | p2p≤2, 1.0 s |
|---|---|---|---|---|
| uscita 0.000 costante | 0.28 s (0%) | 0.48 s (0%) | 0.98 s (0%) | 0.98 s (0%) |
| ultimo valore congelato | 0.27 s (0%) | 0.42 s (0%) | 0.93 s (0%) | 0.90 s (0%) |
| 0 ± 1 mN casuale | non rilevato (98%) | 69% mancati | 100% mancati | 0.98 s (0%) |
| sensibilità 5% (rumore ridotto, offset tenuto) | 0.33 s (0%) | 0.48 s (0%) | 0.98 s (2%) | 0.98 s (0%) |
| sensibilità 20% | 35% mancati | 13% mancati | 62% mancati | 1.50 s (37% mancati) |

Conclusione: configurazione utilizzabile = **(1) riga tutta a zero per ≥ 3–5 campioni** (0 falsi nei dati reali, latenza ~0.1 s) **+ (2) p2p ≤ 2 mN su 3 assi per 1.0 s** (FPR 0.07% a riposo, latenza ~1 s, copre congelato/zero/zero±1 LSB/gain 5%). Non copre sensibilità ridotta ≥ 20% né un sensore cieco che continua a dare rumore normale: serve un controllo indipendente dalla forza.

Deriva: scostamento della media su 1 s rispetto alla tara dei primi 5 s, norma del vettore, nei bag a riposo: fino a 0.51 N (sensor_noise_01 509, baseline_final 511, baseline_final_clean 400, baseline_final_02 309, baseline_clean 124 mN). Nota: baseline_final include un moto lento del robot (Vcmd ≤ 14 mm/s). Conseguenze: soglia "sensore legge ≈ 0" deve stare ≥ ~0.6 N; un controllo di deriva con soglia < 0.5 N darebbe falsi allarmi; offset massimo osservato è ~3% di 15 N, quindi la deriva non invalida l'abort a 15 N ma impedisce di usare soglie di forza basse come prova di contatto. Basato su 5 registrazioni da 17–54 s: nessuna informazione su deriva termica a lungo termine o su creep.

## B. Sensibilità della guardia geometrica (analitica, nessun dato di rigidezza)

Modello: tip comanda in discesa, sensore cieco, contatto legittimo fino a 2 mm sotto il piano nominale (dato del coordinatore), abort a 15 N. La guardia scatta a profondità d = 2 mm + u (u = incertezza di posizione piano/punta), poi il robot si ferma dopo v·T_lat (T_lat ≈ 0.1 s, valore dalla memoria di progetto; non misurato nel pacchetto). Forza finale ≈ k·(2 + u + v·T_lat). Condizione: k ≤ 15/(2 + u + v·T_lat).

k massimo ammissibile [N/mm] (v = velocità di discesa):

| u \ v | 0 | 1 mm/s | 5 mm/s | 10 mm/s | 20 mm/s |
|---|---|---|---|---|---|
| 0 mm | 7.5 | 7.1 | 6.0 | 5.0 | 3.8 |
| 0.5 mm | 6.0 | 5.8 | 5.0 | 4.3 | 3.3 |
| 1 mm | 5.0 | 4.8 | 4.3 | 3.8 | 3.0 |
| 2 mm | 3.8 | 3.7 | 3.3 | 3.0 | 2.5 |
| 5 mm | 2.1 | 2.1 | 2.0 | 1.9 | 1.7 |

(forza a 15 N, penetrazione = 15/k: k=2→7.5 mm, 5→3.0, 7.5→2.0, 10→1.5, 20→0.75 mm.)
Il valore simulato di 20 N/mm non soddisfa la condizione per nessuna combinazione.

Contributi a u dai dati disponibili:
- risoluzione encoder giunti (misurata: 2π/16384 = 0.383 mrad): ≈ 0.12–0.17 mm di punta per sbraccio 0.30–0.45 m (solo quantizzazione, esclude elasticità, giochi, calibrazione cinematica);
- errore di lunghezza utensile ΔL: errore z = ΔL·cos(tilt): 1 mm→≈1 mm; 5 mm→≈5 mm; 10 mm→≈10 mm. È il termine dominante e oggi illimitato perché L è sconosciuta;
- posizione del piano nominale (fissaggio/pezzo): nessun dato.

Tipico peg-in-hole con L non calibrata (±5 mm) darebbe k ≤ ~2 N/mm: la guardia diventa praticamente inutilizzabile senza calibrazione della punta (touch-off sul piano) o senza misura L entro ≲ 0.5 mm.

## C. Cosa serve ancora (voce per voce) e perché blocca

1. **Rigidezza reale del sensore k [N/mm], da una prova di compressione** (spostamento noto fino ≥ 15 N, carico/scarico, 3 ripetizioni, tenuta 30–60 s). Perché: la fattibilità dipende da k ≤ 15/(2+u+v·T): oggi abbiamo solo k=20 simulato (non valido), nessun dato reale; con 4 celle e un pomello (foto) k può essere ordini di grandezza diverso e anisotropo (Fz vs Fx/Fy). Dati attuali: max 3.95 N, nessun contatto, nessuno spostamento di riferimento.
2. **Lunghezza utensile/TCP e offset sensore→punta (mm, ±0.5 mm), con verso e asse.** Perché: errore z = ΔL domina u; nel tf non c'è frame utensile (`axis_5` è l'ultimo), le foto mostrano un'impugnatura, non il peg/vite finale.
3. **Quale sensore/utensile sarà nella configurazione finale di inserimento** (la foto è un handle di hand-guiding). Perché: k, rumore e tara misurati valgono solo per quella geometria.
4. **Posizione del piano nominale e tolleranza (u_piano)**, e conferma del "2 mm sotto il piano" per contatto legittimo. Perché: ogni mm di incertezza toglie ~1 mm di margine.
5. **Velocità massima di discesa in inserimento e latenza end-to-end reale servo→stop (T_lat).** Nei dati: comandi fino a 0.08 m/s (hand guiding), latenza 0.1 s solo da memoria di progetto, non misurata. Perché: v·T_lat riduce k ammissibile (a 20 mm/s: 7.5 → 3.8 N/mm).
6. **Contatore di sequenza o timestamp MCU nel messaggio micro-ROS** (e rate nominale). Perché: `/raw_meas_vector` = F×1000 senza contatore: non si distingue sensore morto da messaggio ripetuto; unico rilevatore oggi è il valore costante.
7. **Registrazione a riposo lunga (≥ 10 min, più sessioni/temperature) con sensore in versione finale.** Perché: abbiamo 3.5 min di riposo, FPR calibrabile solo fino a ~0.3%; per un rilevatore con falsi allarmi/ora servono ore; deriva e creep non caratterizzati.
8. **Prova di guasto reale del sensore** (scollegare/bloccare la lettura, cavo scollegato) registrata. Perché: i test qui sono sintetici; non sappiamo se un sensore cieco reale pubblica 0, ultimo valore, o rumore; nessun bag contiene un guasto.
9. **Joint effort o corrente motori** (oggi NaN) o altro segnale indipendente dalla forza (es. errore di inseguimento comandato-misurato). Perché: il rilevatore da valore costante non copre sensibilità ridotta ≥ 20% né rumore normale con scala errata; servirebbe un secondo canale correlato al carico.
10. **Calibrazione conteggi→N (matrice, tara, cross-talk)** e conferma che raw è mN. Perché: senza non si sa se 1 mN di quantum è fisico o scalato.
