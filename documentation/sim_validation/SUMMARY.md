# Riepilogo lavoro in simulazione (2026-11-30)

Direzione: sviluppare tutto in simulazione con i dati disponibili, idealizzando quelli mancanti
(`controller_helene/ASSUNZIONI_SIM.md`). Nessun hardware, nessuna prova reale.

## Cosa è stato fatto
- **Modello sensore** `controller_helene/scripts/sim_force_sensor.py` (`sim_sensor:=true`): 37-50 Hz con jitter,
  rumore 50 mN (17-100 misurato), offset ±0,22 N, deriva ≤5 mN/s, quantizzazione 1 mN, ritardo, ingresso mano virtuale.
- **Demo hand-guiding** `scripts/sim_hand_guiding_demo.py` + `run_handguiding_demo.sh` (gate nel loop, 6 direzioni).
  6 run: con deadzone del teleop 0,018 N FAIL (deriva a riposo ~1,2 mm/s, arresto mancato); con 0,08 N PASS in tutti i
  4 run (rumore 50 e 100 mN, 2 seed). La deadzone nel codice del teleop e' ancora 0,018 N (non modificata).
- **Strumenti campagna** in `validation_sim_sensor/tools` (copia di quelli in helene-validation/campagna con: opzioni
  `--ids` e `--launch-extra`; i comandi passano da `/helene/cmd_joint_raw` invece di scrivere direttamente sul controller,
  altrimenti il gate si blocca per publisher inatteso).
- **Validazione end-to-end** (Gazebo, gate nel loop; `validation_sim_sensor/results_*`):
  - E6 (NaN 0,5 s): FAILED in ~10 ms ("non finite force/position/dt"), profondita' 1,05-1,1 mm, 1,67 N, 2/2. Il test
    atteso ABORTED ma il nodo finisce FAILED (etichetta, non sicurezza). Ripartenza al recupero del sensore: solo da
    codice/unit test (il harness smette di registrare al FAILED), non verificato end-to-end.
  - E1-E5: esiti attesi (E1_r1 invalido da ripetere).
  - A senza sensore realistico: 7 SUCCESS su 10 validi (rep03 APPROACH a 0,03 mm/s, rep08 bloccato a 3,8 mm, rep01 invalido).
  - Campagna completa con `sim_sensor:=true` (125/131 righe, ferma al blocco D per errore harness
    "simulation did not become ready"): A 2/10, B 17/70, B2 0/9, C 14/18, D 2/6 validi (solo 5 e 20 N/mm),
    E 5 ABORTED, 6 FAILURE, 1 INVALID. La campagna originale (sensore ideale) dava A 10/10.
- Unit test: 85 test, 0 fallimenti (insertion_limits, safety_gate, force_monitor, ...) - sono test unitari, non end-to-end.

## Limiti e cose NON verificate
- Causa del peggioramento con sensore realistico non diagnosticata (ipotesi: tara/`contact_force` troppo sensibili a
  offset/deriva/rumore; oppure doppia scrittura di MoveIt Servo e nodo su `/helene/cmd_joint_raw`). Entrambe da verificare.
- Processi orfani (robot_state_publisher, parameter_bridge, gate) di run precedenti falsarono i primi tentativi; ora
  `pipeline.sh` li chiude. Eseguire sempre da ambiente pulito.
- Stato dei documenti di progetto copiati in `project_docs/`: F2b v2.2 (design: NON pronto per il firmware, vedi sezione 13.5),
  caratterizzazione e analisi sensore da data package (stiffness e lunghezza utensile assenti, creep non misurato),
  report campagna originale.
- Nessun PR: i test in simulazione non sono tutti puliti.
