# Prossimi passi (ripresa settimana prossima), in ordine

1. **Ripetere i trial invalidi**: A_rep01, E1_drop_r1 (`tools/run_env.sh --campaign ... --ids A_rep01,E1_drop_r1`),
   e completare D a 80 e 200 N/mm (l'errore harness "simulation did not become ready" al cambio rigidezza: aumentare
   l'attesa/pulire i processi tra i gruppi). Eseguire da ambiente pulito (nessun gz/robot_state_publisher/bridge orfano).
2. **Diagnosi APPROACH bloccate** (A_rep03 a 0,03 mm/s; 3 su 10 in A con sim_sensor, 4 in E, 3 in D): leggere tracce e
   `/helene/cmd_joint_raw`, verificare se MoveIt Servo (start_servo) scrive zeri che diluiscono il comando del nodo.
3. **Doppia scrittura su `/helene/cmd_joint_raw`**: Servo e screw_insertion_node condividono l'ingresso del gate;
   serve la selezione sorgente (P3 in SAFETY_F2_NOTES.md) o disattivare Servo nei trial di inserimento.
4. **Blocchi a 1-2 mm** (insertion stuck, A/C/D con sim_sensor) e A_rep08 (3,8 mm): verificare effetto di offset/deriva
   su tara e `contact_force`/`target_force`; provare tara piu' lunga o ri-tara prima del contatto (e' un cambio di
   logica: decidere con Alessia).
5. **Etichetta E6**: decidere se un input non finito deve dare ABORTED (come atteso nella campagna) o FAILED
   (come oggi), e allineare test/classificatore. Verificare end-to-end la non-ripartenza al recupero del sensore
   (estendere il harness a registrare dopo FAILED).
6. **Deadzone teleop**: portare da 0,018 a ~0,08 N (dato dai run hand-guiding) e ripetere il demo; poi la demo hand-guiding
   con piu' seed e forza 1-4 N.
7. **M2 firmware simulato** (rampe/latenza/watchdog) e **M4 compensazione del creep** (modello assunto in
   ASSUNZIONI_SIM.md, riga 10), poi **M5 report tesi**.
8. **Firmware F2b**: non e' pronto (project_docs/F2b_design_v2_2.md, decisioni D1-D11 in sez. 13.5).
9. **Richieste a Felix** (blocca F2b e la sostituzione delle assunzioni): schema EN/reset, modello e datasheet TMC,
   meccanica J2/J3 e rampe reali, topologia CAN e ID liberi, flash/NVS/secure boot ESP32, DTR auto-reset, consenso/E-stop
   fisico, utensili (lunghezza/offset), build micro-ROS dei messaggi; piu' dati sensore: prova di compressione con
   spostamento noto fino a 15 N con tenuta 30-60 s (rigidezza e creep), registrazione a riposo >=10 min, calibrazione.
