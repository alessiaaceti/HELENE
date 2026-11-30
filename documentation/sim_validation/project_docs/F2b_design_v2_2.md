# HELENE: progetto F2b, versione 2.2

> **v2.2**: aggiunge la sezione 13 (chiusure di progetto, modello esteso, elenco di ciò che manca). **v2.1**: integra l'approfondimento dei quattro punti critici e l'audit completo del firmware Slave (sezione 12). Dove la sezione 12 contraddice il testo precedente **vale la sezione 12**; le correzioni principali sono già applicate nel testo (marcate *[v2.1]*). Verdetto invariato: **non pronto per l'implementazione del firmware** (12.8 e 13.6).

Solo progettazione. Nessun file del repository, firmware o sorgente modificato; nessun hardware; nessuna prova con motori alimentati, e questo documento **non propone** di passarvi (vedi sezione 9).
Incorpora la revisione avversaria "HELENE F2b: revisione avversaria". Legenda: **[V]** letto da me nel codice (anche per i punti che la revisione dava per verificati: ho riletto quelli citati sotto); **[I]** inferenza o datasheet a memoria, **non verificato**; **[B]** da misurare a banco. I punti [I] e [B] della revisione restano [I] e [B]: non ho nuove evidenze per promuoverli.

Cosa ho riletto io nel codice (nuove evidenze di questa versione)
- [V] Il Master si sottoscrive a `helene_reserved` e ne copia il valore in `g_master2slave.reserved` (Master `main.cpp` ~188-191): oggi qualunque nodo ROS scrive quel byte del frame CAN.
- [V] `setup()` del Master, se il flag EEPROM `g_enable_Nullpunktfahrt` vale 1, fa l'homing di tutti gli assi (frame `operation_ident=2` agli slave, attesa fino a 7,5 s per asse) **prima** di inizializzare micro-ROS (~270-317).
- [V] Gli slave 2 e 3 chiamano `set_acceleration(10000*|trasmissione|)` (Slave `main.cpp` ~316), il Master e gli altri no. [I] Che AMAX sia a 16 bit e quindi troncato è datasheet a memoria.
- [V] `Motor::enable_motor()` porta EN a LOW, `disable_motor()` a HIGH; il costruttore scrive HIGH (`Motor.cpp` 33, 195-203). [I] La polarità DRV_ENN attivo-basso è datasheet.
- [V] `RMW_UXRCE_MAX_HISTORY=4` in `metas/colcon.meta` di micro_ros_platformio.
- [V] Clamp ±2000 tick/s solo sul giunto 1 del Master (circa 0,77 rad/s, calcolo mio); gli slave non saturano nel codice letto; il PC limita a `max_velocity_` (default 2,0 rad/s) in `helene_hardware_interface.cpp` ~36 e ~245.
- [V] Il Master e gli slave hanno `readStringUntil` e attese fino a 2000 ms nel codice dei menu seriali degli slave.
- [V] Nuovo per questa versione: l'ESP32 al reset non ferma da solo il driver TMC se questo resta alimentato. Il costruttore del `Motor` configura i registri solo quando gira; fino ad allora il TMC5160 mantiene i registri precedenti **[I]** (ritenzione dei registri a memoria di datasheet). Se il pin EN (GPIO16) non ha un pull-up esterno, durante il reset resta flottante: **dipendenza hardware da verificare sullo schema** **[B]**. Questo è un percorso di moto indipendente da qualunque protocollo software.

---------------------------------------------------------------------------------------------------

## 1. Principi

1. **Unica catena**: ogni moto ha origine in un comando **firmato dal gate**, verificato dal firmware con un **nonce emesso dal firmware** e con **freschezza dimostrata**. Il PC fuori dal gate (HW interface, agent, DDS) è un *tramite non fidato*.
2. **Niente moto senza ARMED**: boot, config, homing, menu seriali, frame CAN, topic ROS residui non possono muovere un asse se la macchina a stati non è ARMED (o MAINTENANCE con consenso fisico).
3. **Watchdog fuori dal loop**: l'arresto non dipende dal codice che può bloccarsi.
4. **Due stadi di arresto**, senza presumere che togliere coppia sia sicuro.
5. **Dichiarare i limiti**: la chiave è sul PC e nel firmware; chi ha accesso alla seriale/flash o all'host con lo stesso utente è fuori dal modello software. Un MAC non è una barriera fisica: serve un **consenso/E-stop hardware** (decisione D1).

Tre classi, separate come richiesto: **A guasti accidentali**, **B publisher ROS non autorizzati**, **C messaggi vecchi/ripetuti**. Sequenze, epoch, CRC e magic value non autenticati valgono solo per A e C; per B vale solo il MAC (e solo contro chi non ha la chiave).

---------------------------------------------------------------------------------------------------

## 2. Architettura (v2)

### 2.1 Messaggi dedicati (richiesta 5)
Niente più `sensor_msgs/JointState` per il comando. Nuovi tipi in `helene_msgs`, **a dimensione fissa** (nessuna sequenza: niente capacità da dimensionare) e inclusi nella libmicroros con `extra_packages` **[B]**: memoria e tempi di build/runtime da verificare.

`JointCommand`: `uint32 nonce`, `uint32 seq`, `uint32 echo`, `uint8 mode` (JOG/INSERTION), `uint8 flags` (ARM, STOP), `int32[6] velocity_urad_s` (interi: nessun problema di serializzazione float nel MAC), `uint8[16] mac` (HMAC-SHA256 troncato a 128 bit su tutti i campi precedenti, little-endian canonico).
`FwStatus` (firmware -> PC, 50 Hz): `uint32 boot_id`, `uint32 nonce`, `uint32 cycle`, `uint32 last_seq`, `uint8 state`, `uint8 trip_cause`, `uint8 slave_armed_mask`, `uint8 slave_alive_mask`, `uint8 consent`. Non firmato: se falsificato al massimo causa un rifiuto.
La telemetria `esp_joint_states` resta per `ros2_control`.

### 2.2 Chi fa cosa
- **Gate (PC, fidato)**: clamp e controllo di finitezza **prima** del MAC; costruisce `JointCommand` con il `nonce` e il `cycle` letti dall'ultimo `FwStatus` fresco (`echo = cycle`); `seq` progressiva per nonce; firma. Unico a conoscere la chiave sul lato PC.
- **HW interface (tramite non fidato)**: inoltra byte per byte il `JointCommand` del gate sul topic del firmware. **Non** legge più `hw_commands_velocity_` per il comando; il velocity controller non è più nel percorso del moto (resta per le interfacce `ros2_control`). Il confronto `hw_cmd == out_joint` **non esiste più** (richiesta 6). Il suo silenzio su perdita del gate (F2a) resta come difesa in profondità, ma la sicurezza non dipende da lui.
- **Master (fidato)**: verifica MAC, nonce, seq, `echo`/freschezza, limiti; macchina a stati; gestisce il globale TRIP; conosce lo stato di ogni slave.
- **Slave (fidati nei limiti del CAN)**: macchina a stati locale, watchdog indipendente, limiti locali, stato verso il Master.
- **Consenso fisico**: ingresso hardware letto dal Master (e idealmente su una linea comune agli slave).

### 2.3 Protocollo di freschezza (sostituisce il credito di rinnovo)
1. Il firmware emette `FwStatus` a 50 Hz con `cycle` crescente e conserva in un anello l'istante di emissione `t_emit[cycle]` per gli ultimi 64 cicli (1,28 s).
2. Il gate riceve lo status, e inserisce l'ultimo `cycle` visto come `echo` in ogni comando (100 Hz, l'eco si ripete per 2 comandi).
3. Il firmware accetta un comando solo se: size/campi ok (nessuna lunghezza variabile: il caso `velocity.size` 1-5 non esiste più, richiesta 5); MAC valido; `nonce == nonce corrente`; `(uint32)(seq - last_seq)` in `[1, K]` con sottrazione unsigned; `echo` nell'anello e **non decrescente**; `età = adesso - t_emit[echo] <= T_fresh`; `|v_j| <= v_max_j` del `mode`; `mode` coerente con l'armo.
4. A ogni accettazione: `deadline = t_accept + T_wd`. **Mai** somme di crediti.
5. Perché funziona: l'età misurata è un limite superiore dell'età reale del comando (il gate ha composto il comando dopo aver ricevuto lo status emesso a `t_emit`); non serve sincronizzare gli orologi; un replay ha `echo` vecchio o `seq` duplicata; un mittente a 200 Hz non sposta la scadenza; uno stallo di PC, agent o seriale rende `echo` vecchio e fa scattare il trip in modo rilevabile. Cade solo se *entrambi* i versi del collegamento sono vivi, il che è la proprietà voluta.
6. Rifiuti: un comando rifiutato **non rinnova** il deadline. N rifiuti consecutivi o `|v|` oltre limite per più di T_rej -> TRIP (disponibilità sacrificata per sicurezza, come dichiarato).

### 2.4 Nonce e riarmo (richiesta 4, correzione 1a)
- *[v2.1]* Il nonce (**64 bit**) è generato **dal firmware** a ogni **ingresso in LATCHED** (boot e ogni TRIP), pubblicato in `FwStatus`, e **non si ripete mai** *finché chiave e contatore di boot condividono lo stesso archivio persistente e non vengono mai resettati separatamente*. Calcolo: `HMAC(chiave, boot_counter ‖ trip_counter ‖ esp_random ‖ chip_id)` troncato. `esp_random()` non è assunto come RNG vero **[I]** (richiede radio o `bootloader_random`): il non-ripetersi poggia sul contatore persistente, non sul caso. Il nonce **non** ruota al completamento dell'ARM (nessun handshake di riallineamento): l'ARM è usabile una sola volta perché dopo il trip si rientra in LATCHED con nonce nuovo.
- *[v2.1]* **Persistenza**: il contatore di boot è scritto in flash con doppio slot (slot A/B con CRC e numero di generazione) e riletto prima di usarlo; se la lettura/scrittura fallisce il Master **resta LATCHED** e non accetta ARM. Nessuna scrittura in flash fuori da BOOT/LATCHED/MAINTENANCE (vedi 12.2: un `EEPROM.commit()` ferma la cache di flash su entrambi i core **[I]**).
- *[v2.1]* **Regola di provisioning**: se la flash viene cancellata (contatore azzerato) la **chiave deve essere ruotata**; il modello offline mostra che con contatore azzerato e stessa chiave un replay viene accettato (12.1). Chiave e contatore vivono nello stesso archivio.
- `seq` riparte da 1 per ogni nonce e il MAC include il nonce: un bag registrato in una sessione precedente ha un nonce che il firmware non riconosce più, quindi **un `ros2 bag play` non può riarmare**, né muovere.
- **Riarmo = azione dell'operatore in tre passi**: (1) consenso fisico attivo; (2) `~/rearm` del gate (richiede anche il heartbeat del monitor di forza OK per 2 s, come oggi) che invia un comando con `flags=ARM` firmato col nonce corrente; (3) il firmware richiede M comandi consecutivi validi a velocità zero in almeno T_arm, poi passa ad ARMED *[v2.1]* **senza ruotare il nonce** (il nonce è già unico per questa fase di LATCHED e ruota al prossimo trip o boot).
- Lo stesso schema vale tra HW interface e gate: ogni epoch del gate viene accettata solo dentro la procedura di riarmo (non più automaticamente a ogni MAC valido).

### 2.5 Percorsi di moto: eliminati o inclusi nella macchina a stati
Vedi sezione 3 (requisiti 1, 3) e la ricerca dei bypass in sezione 8.

---------------------------------------------------------------------------------------------------

## 3. I dieci requisiti

Formato: **Attuale / Modifica / Responsabile / Proprietà / Test / Dipendenze hw.** Tutti i test sono senza motori alimentati (sezione 9).

### R1. Nessun moto automatico al boot, incluso l'homing da EEPROM
- **Attuale [V]**: con `g_enable_Nullpunktfahrt==1` il `setup()` del Master esegue l'homing completo prima di micro-ROS; gli slave 2 e 3 ricevono `operation_ident=2`. Un reset del Master (brownout, reset dell'agent via DTR [I]) riporta il braccio in homing.
- **Modifica**: il flag EEPROM non avvia più nulla al boot (ignorato o rinominato "homing consentito in MAINTENANCE"). Il boot porta tutti gli assi in LATCHED con VMAX=0 scritto *per prima cosa* nei registri del TMC, prima di ogni `delay`. Homing solo in MAINTENANCE (R3) con consenso fisico e comando firmato. Policy di coppia al boot: decisione D2. Il costruttore deve scrivere `VMAX=0` e RAMPMODE=velocità senza passare da posizionamento. **[B]** Verificare lo schema: pull-up su EN (GPIO16) durante il reset e ritenzione dei registri TMC.
- **Responsabile**: firmware Master e slave; hardware per il pull-up.
- **Proprietà**: dopo qualsiasi reset il braccio non si muove finché non c'è un riarmo di operatore.
- **Test**: unit test host sulla macchina a stati (boot non emette VMAX diverso da 0); a banco, driver disabilitati: logic analyzer su SPI verso il TMC e su EN, 20 reset consecutivi (incl. riavvio dell'agent): nessuna scrittura VMAX≠0, nessun frame CAN `operation_ident≠0`. Con flag EEPROM=1 e =0.
- **Dipendenze hw**: pull-up/pull-down di EN, schema TMC, accesso a logic analyzer, cablaggio del consenso.

### R2. Watchdog di Master e slave indipendenti dal loop principale
- **Attuale [V]**: il watchdog è in `loop()` (Master ~493, slave ~449) insieme a codice che può bloccarsi: menu seriale con `readStringUntil` (1 s) e attese fino a 2000 ms, homing fino a 7,5 s, ping di agent fino a 10 ms nel callback. Il watchdog degli slave vale solo per `g_state` 0 o 1 [V].
- **Modifica (in due strati)**:
  1. **Task di sicurezza FreeRTOS** a priorità sopra `loop`, ogni 2 ms: controlla `deadline` (Master) o ultimo frame valido (slave); alla scadenza esegue lo **stadio 1** (R9). L'SPI del TMC protetta da mutex con priorità ereditata e timeout breve.
  2. **Timer hardware (ISR in IRAM)** a finestra: il task di sicurezza lo riarma a ogni giro; se il task non riarma entro T_backstop l'ISR porta **EN alto** con una scrittura diretta di registro (nessuna SPI), cioè lo stadio 2 forzato.
  - Slave: watchdog indipendente da `g_state` (anche in homing o in stati ≥3). Nessun `delay` né lettura seriale bloccante in ARMED: i menu seriali sono accettati solo in MAINTENANCE e in modo non bloccante. Il ping bloccante del callback viene tolto.
  - *[v2.1]* **Limiti dichiarati** (12.2): la garanzia di HOLD vale solo se il task di sicurezza è vivo, è l'**unico proprietario del bus SPI del TMC** (o ogni accesso ha un mutex con tempo di tenuta limitato) e nessuna operazione di flash è in corso. L'ISR di backstop non può fare SPI: può solo portare EN alto (DISABLE). Se tutto il software è bloccato, l'HOLD **non è garantibile**: il TMC resta nell'ultimo stato [I]. Per J2/J3 questo si risolve solo con hardware o con un dato meccanico (D2, D7).
- **Responsabile**: firmware Master e slave.
- **Proprietà**: l'arresto avviene anche se `loop()` è bloccato o il task micro-ROS è bloccato *[v2.1: solo alle condizioni sopra]*; limite superiore dichiarato = T_wd + latenza del task (+ latenza ISR per il solo DISABLE).
- **Test**: banco con motori scollegati e EN su logic analyzer: iniettare `delay(3000)` nel loop (Master e slave), una lettura seriale pendente sullo slave, un blocco del task micro-ROS; misurare dal momento dell'ultimo comando valido a SPI VMAX=0 e a EN alto. Fault injection del task di sicurezza stesso (ISR di backstop). Test host con orologio finto.
- **Dipendenze hw**: pin EN raggiungibile da ISR; logic analyzer.

### R3. Tutti i comandi CAN di configurazione dentro la macchina a stati
- **Attuale [V]**: i frame CAN con ID `20+giunto` eseguono `enable_motor` (op 3), `disable_motor` (op 2), scrittura EEPROM (op 1, 4, 5), homing (op 7) sul Master (~436-460) e sugli slave, **senza stato**. Il flag EEPROM può essere riscritto da CAN (op 4) e al reset successivo parte l'homing.
- **Modifica**: nuovo stato **MAINTENANCE**, raggiungibile solo da LATCHED con il consenso fisico in posizione MAINT al boot (uscita = reset). I frame di config vengono ignorati e contati in ogni altro stato; in ARMED un frame di config è anomalia -> TRIP. In MAINTENANCE i comandi che muovono (homing, enable) richiedono pressione continua sul consenso (hold-to-run) e un limite di velocità basso.
- **Responsabile**: firmware Master e slave.
- **Proprietà**: nessuna sorgente di moto fuori da ARMED/MAINTENANCE-con-consenso.
- **Test**: unit test: ogni op di config in ogni stato; banco: frame CAN iniettati con un generatore in tutti gli stati, SPI e EN osservati: nessun VMAX≠0 fuori da MAINTENANCE; riscrittura del flag EEPROM rifiutata fuori MAINTENANCE.
- **Dipendenze hw**: consenso fisico per giunto/arco; un generatore/analizzatore CAN. Il CAN resta non autenticato (vedi D5).

### R4. Protocollo end-to-end: nonce del firmware, freschezza, sequenza, MAC
- **Attuale [V]**: il callback accetta ogni `JointState` con `size != 0`: nessun nonce, età, sequenza o MAC; l'epoch proposta nel v1 era scelta dal mittente (replay con ARM valido in ARMED dopo reset, revisione 1a).
- **Modifica**: sezioni 2.1-2.4. Chiave condivisa gate-firmware con provisioning (D4); HMAC-SHA256 (hardware SHA dell'ESP32 / mbedTLS **[B]**: costo a 100 Hz da misurare).
- **Responsabile**: gate, firmware Master, `helene_msgs`.
- **Proprietà**: un messaggio vale solo (a) con la chiave, (b) per il nonce corrente, (c) una volta, (d) se più giovane di T_fresh. Replay di bag e publisher residui senza chiave non muovono. Contro chi ha chiave o flash: nessuna protezione (dichiarato).
- **Test**: host: registra una sessione valida, "resetta" (nuovo nonce), rigioca: 100 % rifiutata; raffiche 0,5/1/5 ms; mittente a 200 Hz: deadline mai oltre `adesso+T_wd`; eco vecchia di 400 ms rifiutata; seq vicine a 2^32-1; salto K e K+1. Banco senza motori: `ros2 bag play` di una sessione reale dopo reset: nessuna scrittura VMAX≠0.
- **Dipendenze hw**: hardware SHA dell'ESP32; memoria/tempo del Master **[B]**; EEPROM per il contatore di boot.

### R5. Messaggio dedicato al posto di `JointState`
- **Attuale [V]**: tipo generico; `frame_id` senza buffer; array con capacità 6; qualsiasi publisher di `sensor_msgs/JointState` si collega.
- **Modifica**: `JointCommand`/`FwStatus` a dimensione fissa (2.1); rimozione della sottoscrizione `helene_reserved` e (a meno di esigenza) dei topic LED dal percorso di comando; le funzioni LED non scrivono più nella struttura CAN dei comandi.
- **Responsabile**: `helene_msgs`, HW interface, firmware Master.
- **Proprietà**: un publisher di tipo diverso non si collega proprio (classe A/C gratis); nessuna deserializzazione parziale.
- **Test**: `ros2 topic info -v` sul topic con un publisher `JointState` e uno `ros2 topic pub`: nessun match; fuzz su messaggi troncati/lunghezze sbagliate; il firmware con agent reale senza motori.
- **Dipendenze hw**: ricompilazione libmicroros **[B]**.

### R6. Eliminare il confronto asincrono `hw_cmd == out_joint`
- **Attuale [V]**: il HW interface legge `gate_alive` con `spin_some` in `read()` (~174) mentre il controller riceve il comando in un altro thread; falsi stop (3a) o comandi vecchi accettati per tolleranza (3b, [V] sul meccanismo di coda).
- **Modifica**: il comando è unico, firmato dal gate e inoltrato così com'è: nessun confronto, nessuna età locale del HW interface nella catena di fiducia. `hw_commands_velocity_` non contribuisce al moto.
- **Responsabile**: gate, HW interface.
- **Proprietà**: l'unico comando che può muovere è quello firmato; ritardi e code del PC producono solo rifiuti o trip.
- **Test**: launch_testing con rampa continua per 10 min sotto carico CPU: zero latch spurii; SIGSTOP di `ros2_control_node` per 50, 140 e 290 ms con un firmware simulato sull'host: nessun comando con eco più vecchio di T_fresh accettato.
- **Dipendenze hw**: nessuna.
- **Conseguenza (D3)**: l'esecuzione di traiettorie MoveIt via `helene_trajectory_controller` non passa più dal gate e quindi non può muovere il robot, a meno di un traduttore traiettoria->velocità dentro il gate.

### R7. Rilevamento di reset o perdita di uno slave e arresto globale
- **Attuale [V]**: il frame slave->Master (ID 10+giunto) porta angolo e velocità (2 long) e nessuno stato [V per la forma, dalla struttura dell'union]; il Master non sa se uno slave è stato resettato, e continua ad ARMED con gli altri assi.
- **Modifica**: frame di **stato** per slave (nuovo ID, 50 Hz) con `boot_counter` (8 bit), `state`, `fault`, `last_cmd_counter` (eco del contatore di comando ricevuto), `armed_gen`. Il Master dichiara **TRIP globale** se: manca il frame di stato per più di T_s; il `boot_counter` cambia; lo stato non è ARMED mentre il Master è ARMED; l'eco del contatore non avanza. Il TRIP globale invia un frame di STOP a tutti gli slave con latch e `armed_gen` incrementato; gli slave in LATCHED rifiutano comandi finché non ricevono un frame ARM con la nuova `armed_gen` (dalla procedura di riarmo del Master, con consenso fisico).
- **Responsabile**: firmware Master e slave.
- **Proprietà**: nessun asse prosegue da solo quando un altro è fuori dal gruppo; uno slave che si resetta non riparte.
- **Test**: banco senza motori: reset di uno slave durante ARMED -> trip entro T_s e nessun frame con `operation_ident=1` dopo; spegnimento/riaccensione, cavo CAN scollegato, slave bloccato (R2); loop dello slave bloccato.
- **Dipendenze hw**: *[v2.1]* il bus CAN è a **200 kbps** [V: `CAN_SPEED_200KBPS` in Master e Slave]. Carico calcolato (stima mia, ciclo 19 ms): attuale 33 % nominale / 40 % con stuffing massimo; con 5 frame di stato a 50 Hz 48 % / 58 %. Margine accettabile, ma priorità e ID vanno fissati (12.3); carico reale e latenza **[B]**.
- **Limite**: un nodo CAN malevolo può falsificare i frame di stato (il CAN non è autenticato); contro questo serve un anello hardware comune (D5).

### R8. Limiti di velocità coerenti su PC, Master e slave
- **Attuale [V]**: PC limita a 2,0 rad/s per giunto (default), il Master satura solo il giunto 1 (circa 0,77 rad/s), gli slave non saturano nel codice letto. Sopra 0,77 rad/s il moto cartesiano si deforma senza errore.
- **Modifica**: una **tabella unica** di `v_max_j` e `a_max_j` (output side, per modo JOG e INSERTION) in un file condiviso, usata da: gate (clamp prima del MAC), HW interface (parametri), Master (rifiuto, non clamp, del comando oltre limite per il giunto 1 e per gli altri), slave (saturazione locale del target in unità motore e del registro VMAX a 23 bit). Anche AMAX/D1/DMAX vengono scritti esplicitamente per giunto dentro il campo di validità del registro e riletti per conferma (**[I]** l'ampiezza a 16 bit va verificata da datasheet e da lettura registro).
- **Responsabile**: gate, firmware Master e slave, configurazione.
- **Proprietà**: nessun comando valido può superare i limiti su nessun giunto; i limiti non divergono tra componenti.
- **Test**: host: tabella unica -> generazione di costanti verificate (stesso valore in tutti i componenti, controllo CI); unit test di limite al bordo e oltre; banco senza motori: trasmettere comandi oltre limite e osservare che SPI non scrive mai VMAX oltre il valore calcolato.
- **Dipendenze hw**: rapporti di trasmissione (3,5; -84,48; -37,77; -4,75; -3; 1 [V]) e velocità mecc. ammesse (dato dell'utente).

### R9. Arresto in due stadi, senza presumere che togliere coppia sia sicuro
- **Attuale [V]**: allo scatto il Master fa `set_velocity(0)` (VMAX=0) sul proprio asse e invia `operation_ident=0` agli slave; non c'è secondo stadio, non c'è controllo del fermo. [I] In modo velocità decelera AMAX; D1/DMAX non c'entrano; su J2/J3 l'AMAX è potenzialmente troncato.
- **Modifica**:
  - **Stadio 1 (S1)**: VMAX=0 su tutti gli assi **con coppia di tenuta**, con rampe esplicite e *coordinate* (stesso T_ramp per tutti, `a_j = v_max_j/T_ramp`, nei limiti del registro); il Master invia lo STOP agli slave **prima** di fermare il proprio asse (oggi lo ferma subito [V]).
  - **Controllo di fermo**: dopo `T_ramp + margine` si leggono gli encoder AS5048 (misura fisica, indipendente da `get_vactual` [V per la fonte della telemetria]); se un asse si muove ancora (`|Δθ| > ε` su una finestra) o uno slave non risponde, si passa allo **stadio 2 (S2)**.
  - **S2** per giunto, da **tabella di policy** `S2_action[j] ∈ {DISABLE (EN alto), HOLD (riscrivi VMAX=0 e mantieni coppia), REDUCE}`. Il default per J2 e J3 (riduzioni 84:1 e 38:1, irreversibilità non nota) è HOLD finché non c'è un dato meccanico (D2).
  - **Backstop**: l'ISR di R2 forza EN alto solo per i giunti con policy DISABLE; per HOLD segnala l'allarme e ripete VMAX=0.
- **Responsabile**: firmware Master e slave; configurazione della policy.
- **Proprietà**: l'arresto non assume che togliere coppia sia innocuo, è coordinato, ed è verificato con una misura fisica.
- **Test**: banco senza motori: tempi da ultimo comando valido a SPI VMAX=0 e a EN (logic analyzer) con lettura simulata degli encoder (inietto angoli costanti o in movimento sull'AS5048 simulato/ingresso SPI emulato) per verificare il passaggio S1 -> S2 e la policy per giunto. **Non** misuro tempi di arresto meccanici: richiederebbero motori alimentati (sezione 9).
- **Dipendenze hw**: comportamento meccanico a coppia tolta (dato D2), cablaggio EN per giunto, accesso agli encoder.

### R10. Criterio ΔF massimo durante l'inserimento
- **Attuale**: l'insertion node usa soglie e un monitor PC (F4/heartbeat); un arresto a distanza non limita l'aumento di forza. In contatto vale **[I]** `ΔF ≈ k_contatto · v · T_stop` (revisione; esempio numerico [I]): 2 mm/s, 0,5 s, 20 N/mm danno circa 20 N.
- **Modifica**:
  1. Parametro **`ΔF_max`** (decisione D6). Vincolo: `v_ins ≤ ΔF_max / (k_max · T_stop_worst)`, con `T_stop_worst` **misurato** (sezione 6) e `k_max` la rigidezza di contatto peggiore (**[B]**: da misurare con sensore e molla).
  2. Il modo INSERTION (flag firmato nel comando, cambiabile solo con riarmo) usa una tabella `v_max` molto più bassa e un limite di accelerazione.
  3. **Interlock di forza nel firmware**: il Master legge già la forza dal sensore CAN (MsgID 0x20, [V]). All'ingresso in INSERTION si cattura `F0`; si fa TRIP se `|F − F0| > ΔF_trip` o `|F| > F_abs`, o se il dato del sensore è più vecchio di T_force (sensore morto). Così la protezione di forza sopravvive alla morte del PC.
  4. Il monitor PC resta come secondo livello.
- **Responsabile**: gate (profilo di velocità), firmware Master (interlock), configurazione.
- **Proprietà**: in contatto l'aumento di forza durante un arresto è limitato da progetto e da interlock indipendente dal PC.
- **Test**: host: simulazione con modello molla e T_stop del budget per dimostrare il vincolo `ΔF ≤ ΔF_max`; banco senza motori: carico **a mano** sul sensore (motori disabilitati, EN alto) per misurare la latenza sensore -> CAN -> Master -> EN/SPI e il comportamento con sensore scollegato o ferma. Il test dinamico con moto reale non è in questo piano.
- **Dipendenze hw**: sensore di forza CAN e relativa risoluzione (int16, scala non letta), frequenza di campionamento effettiva **[B]**.

---------------------------------------------------------------------------------------------------

## 4. Diagramma dei flussi

```
 monitor forza (F4) --heartbeat--> |        produttori (Servo, teleop, insertion) --cmd_*_raw--> |
                                   v                                                              v
                      +--------------------------------------------------------------+
                      | GATE (fidato, chiave K)                                      |
                      |  LOCKED/ARMED, rearm, clamp+finitezza, tabella limiti        |
                      |  JointCommand{nonce, seq, echo, mode, flags, v[6], MAC}      |
                      +-----------------------+--------------------------------------+
                               FwStatus{nonce,cycle,...} ^        | JointCommand firmato
                                                         |        v
        HW interface (tramite NON fidato: inoltra, non interpreta, nessun hw_cmd)  <-- velocity controller (solo interfacce)
                                                         ^        |
        micro-ROS agent  <==== seriale 460800 (storia XRCE 4, buffer tty/USB) ====>
                                                         |        v
 +--------------------------------------------------------------------------------------+
 | MASTER ESP32:  verifica MAC/nonce/seq/echo(età<=T_fresh)/limiti/mode                  |
 |  deadline = t_accept + T_wd   <== task di sicurezza (2 ms) <== ISR backstop (EN alto) |
 |  FSM: BOOT -> LATCHED -> ARMING -> ARMED -> TRIP_S1 -> TRIP_S2 -> LATCHED             |
 |  consenso fisico (D1), interlock forza (R10), stato slave (R7)                        |
 +-------------------------------------+------------------------------------------------+
         comandi CAN {op, cmd_counter, armed_gen, v}  |  ^ stato slave {boot_ctr, state, echo, angle}
                                                      v  |
 +--------------------------------------------------------------------------------------+
 | SLAVE 2-6: FSM BOOT->LATCHED->ARMED, watchdog task + ISR, limiti locali, config solo MAINTENANCE |
 +-------------------------------------+------------------------------------------------+
                                       v
                          TMC (VMAX, rampa AMAX, EN) -> motore -> encoder AS5048 (controllo di fermo)

 Arresto: TRIP -> S1 (VMAX=0, coppia di tenuta, rampe coordinate) -> controllo fermo da encoder ->
          S2 per giunto (policy: DISABLE/HOLD) ; riarmo solo con consenso fisico + nonce nuovo.
```

---------------------------------------------------------------------------------------------------

## 5. Macchine a stati

### 5.1 PC (gate e HW interface)
```
GATE:  LOCKED --(heartbeat monitor OK >= 2 s, FwStatus fresco e LATCHED, consenso presente, ~/rearm)--> ARMED
       ARMED --(heartbeat perso | comando non finito | publisher non previsto | FwStatus perso | TRIP del firmware | ~/lock)--> LOCKED
       LOCKED: pubblica solo comandi a velocità zero firmati (se c'è nonce valido) o silenzio.
RELAY (HW interface): INACTIVE --(gate+FwStatus visti)--> RELAYING --(gate perso, 150 ms)--> MUTE (silenzio, difesa in profondità)
       MUTE esce solo con un nuovo comando firmato del gate (nessun contatore da solo).
```

### 5.2 Master
```
BOOT (VMAX=0 per primo, nessun moto, nessun homing, nonce generato)
  -> LATCHED  (emette FwStatus; accetta solo ARM firmato o ingresso in MAINTENANCE)
  -> ARMING   (ARM valido + consenso + M comandi zero validi in >= T_arm)
  -> ARMED    (comandi firmati e freschi; deadline = t_accept + T_wd; slave tutti ARMED; interlock forza)
  -> TRIP_S1  (causa: watchdog | rifiuti ripetuti | limite | slave non ARMED o perso | forza | config in ARMED | STOP)
  -> TRIP_S2  (se un asse si muove ancora o non risponde, per policy giunto)
  -> LATCHED  (nonce ruotato; riarmo solo con consenso + ARM nuovo)
MAINTENANCE: da LATCHED con consenso in posizione MAINT al boot; config e homing con hold-to-run; uscita = reset.
```

### 5.3 Slave
```
BOOT (VMAX=0) -> LATCHED (boot_counter++ , stato verso il Master)
  -> ARMED  (frame ARM del Master con armed_gen corrente + consenso/anello hw)
  -> STOP_S1 (STOP dal Master | nessun frame valido per T_slave | contatore di comando non avanza | task di sicurezza)
  -> LATCHED (riarmo con nuova armed_gen)
MAINTENANCE: menu seriali e config solo qui; mai bloccanti in ARMED.
```

---------------------------------------------------------------------------------------------------

## 6. Dimensionamento (misure necessarie, nessuna a motori alimentati)

Parametri: `T_fresh`, `T_wd`, `K`, `T_s`, `T_rej`, `T_arm`, `M`, `ε`, `T_ramp`, `T_force`.
Misure [B], tutte con motori scollegati e pin osservati: (1) latenza PC->firmware e firmware->PC a 100/50 Hz per almeno 10 minuti sotto carico CPU, con marcatori GPIO e logic analyzer; (2) massimo durata del loop e delle sezioni critiche; (3) latenza del task di sicurezza e dell'ISR; (4) perdita/riordino dello stream XRCE con storia 4 [V la costante, B il comportamento]; (5) tempo di calcolo HMAC a 100 Hz sul Master; (6) latenza CAN con 5 slave a 50 Hz di stato; (7) tick del gate e del `ros2_control` sotto carico MoveIt; (8) latenza sensore di forza -> Master. `T_stop_worst` e la rampa vera dei TMC **non** sono misurabili senza moto: restano un dato aperto e **bloccano** i parametri di R10 (sezione 9).

---------------------------------------------------------------------------------------------------

## 7. Failure matrix aggiornata

| # | Guasto/attacco | Classe | Esito atteso v2 | Componente | Prova |
|---|---|---|---|---|---|
| 1 | Gate SIGKILL/SIGSTOP | A | nessun comando fresco: deadline scade, TRIP S1, LATCHED | firmware | host + banco |
| 2 | Contatore/alive falsificato (nodo ROS) | B | irrilevante: la sicurezza non usa più alive | gate+fw | host |
| 3 | Secondo gate/publisher residuo | A,B | senza chiave rifiutato; con chiave stessa epoch non ammessa fuori riarmo | gate+fw | host |
| 4 | Publisher diretto sul topic del firmware | B | rifiutato (MAC) | fw | banco |
| 5 | Replay di bag con ARM valido | C | rifiutato (nonce ruotato) | fw | host+banco |
| 6 | Burst/messaggi vecchi dopo stallo agent/seriale | C | eco vecchia, rifiutati; deadline non spostato | fw | host+banco |
| 7 | Mittente a 200 Hz | A | deadline = t_accept+T_wd, nessuna somma | fw | host |
| 8 | `ros2_control_node` SIGKILL/SIGSTOP | A | nessun comando fresco -> TRIP | fw | banco |
| 9 | Agent SIGKILL/riavvio (reset via DTR [I]) | A | reset Master -> BOOT/LATCHED senza moto (R1) | fw | banco |
| 10 | Seriale scollegata/ricollegata | A | trip, nessuna ripartenza senza riarmo | fw | banco |
| 11 | Reset del Master con flag EEPROM=1 | A | nessun homing (R1) | fw | banco |
| 12 | Frame CAN di config in ogni stato | A,B | ignorato; in ARMED -> TRIP (R3) | fw | banco |
| 13 | `ros2 topic pub helene_reserved` / LED | B | sottoscrizione rimossa (R5) | fw | banco |
| 14 | Loop del Master bloccato (delay iniettato) | A | task + ISR portano a S1/S2 (R2) | fw | banco |
| 15 | Loop dello slave bloccato (menu seriale, homing) | A | watchdog indipendente (R2) | fw | banco |
| 16 | Slave resettato in ARMED | A | TRIP globale (R7) | fw | banco |
| 17 | CAN interrotto | A | slave in S1 da soli; Master in TRIP | fw | banco |
| 18 | Slave non risponde allo STOP / asse ancora in moto | A | S2 per policy giunto (R9) | fw | banco (encoder simulato) |
| 19 | Sensore di forza morto o forza fuori soglia in INSERTION | A | TRIP da interlock (R10) | fw | banco (carico a mano, motori OFF) |
| 20 | Comando oltre limite | A,B | rifiuto/saturazione coerente (R8) | gate+fw | host+banco |
| 21 | `velocity.size` parziale | A | tipo fisso: non esiste (R5) | msg | fuzz |
| 22 | Reset ESP con TMC ancora alimentato (ritenzione VMAX [I]) | A | dipende dall'hw: pull-up su EN; verifica schema | hw | banco |
| 23 | Rearm da nodo ROS non autorizzato | B | richiede consenso fisico + nonce + MAC | gate+fw | banco |
| 24 | Attaccante con accesso a chiave/seriale/CAN | -- | **non coperto** | -- | dichiarato |
| 25 | Nodo CAN che falsifica stato/frame | B | **non coperto** senza anello hw/CAN autenticato | -- | dichiarato |

---------------------------------------------------------------------------------------------------

## 8. Ricerca di percorsi che aggirano il latch

Trovati e coperti dal v2: (1) homing da EEPROM al boot **[V]**; (2) frame CAN di config (op 7 homing, 3 enable, 4 scrittura flag) **[V]**; (3) menu seriali degli slave **[V]**; (4) `helene_reserved` **[V]**; (5) ripresa automatica dopo watchdog (`else if (g_first_command_received)`) **[V]**; (6) replay del bag con ARM **(logico)**; (7) comando parziale `size` 1-5 **[V]**; (8) slave resettato che resta fuori dal gruppo; (9) topic LED che scrivono nella stessa struttura `g_master2slave` del frame CAN **[V]** (rischio di corruzione: gli stati CAN vanno costruiti da una copia privata).
Nuovi o ancora aperti:
- **Ritenzione dei registri TMC al reset dell'ESP [I]**: potrebbe lasciare il motore in moto fino alla riconfigurazione; dipende dall'hardware dell'EN. Aperto (D7).
- **Scrittura diretta dei registri TMC via SPI esterna** o debug/JTAG: non coperto.
- **Percorso MoveIt trajectory controller -> HW interface**: oggi il controller è `--inactive` [V], ma se attivato è un secondo produttore verso `hw_commands`. Nel v2 `hw_commands` non muove, quindi il percorso è chiuso; il costo è D3.
- **Riflash via seriale (dialout)**: aggira tutto; fuori modello (D4/D1).
- **Brownout del Master durante il riarmo**: ripartenza in BOOT/LATCHED, copre.
- **Sequenza di riarmo con consenso bloccato in posizione "on" (ponticello)**: va dichiarato; il consenso deve essere hold-to-run o a impulso, non un interruttore tenibile.
- **Anelli di retroazione dei limiti**: un limite diverso tra PC e firmware dà trip ripetuti (disponibilità), non moto.
Non ho fatto una ricerca esaustiva su tutto `Helene_ESP_Slave/src/main.cpp` (circa 1400 righe): resta da fare riga per riga su ogni chiamata a `tmc.set_velocity`, `set_position`, `enable_motor`.

---------------------------------------------------------------------------------------------------

## 9. Piano di test progressivo (nessuna prova con motori alimentati)

Questo piano **si ferma prima** di qualsiasi moto reale. Non propongo di passare ai motori alimentati: richiede una decisione tua separata dopo che tutti i gate sotto sono superati e documentati.
- **G0 Host/CI**: unit test su validazione, macchine a stati e limiti con orologio finto e fuzz di deserializzazione; controllo CI che la tabella limiti sia identica in tutti i componenti.
- **G1 PC**: launch_testing del gate e del relay con firmware simulato sul PC (nonce, eco, seq, replay, SIGSTOP/SIGKILL dei processi); negativi per ogni regola (mutazione).
- **G2 Firmware su banco, motori e driver scollegati o disabilitati**: logic analyzer su SPI verso i TMC, EN, CAN; fault injection su loop, task, seriale, agent, DTR, reset; failure matrix righe 1-23 senza carico.
- **G3 Catena di forza, motori OFF**: carico a mano sul sensore, latenza di interlock.
- **G4 Revisione e firma**: tutte le righe della failure matrix con esito misurato; l'utente decide su D1-D7.
- **Oltre G4**: tempo e distanza di arresto reale, rampe TMC, rigidezza di contatto, ΔF dinamico. **Richiedono motori alimentati e non sono proposti qui.** Finché mancano, R9 (T_ramp) e R10 (`v_ins`) restano parametrizzati ma non dimostrati.

---------------------------------------------------------------------------------------------------

## 10. Elenco delle modifiche firmware

Master: macchina a stati (BOOT/LATCHED/ARMING/ARMED/TRIP_S1/TRIP_S2/MAINTENANCE); VMAX=0 come prima azione del boot; rimozione homing da boot e da frame CAN fuori MAINTENANCE; validazione di `JointCommand` (MAC, nonce, seq unsigned, echo e anello `t_emit`, limiti, mode); `FwStatus` a 50 Hz; generazione nonce con contatore di boot persistente; task di sicurezza + ISR backstop per EN; rimozione di `rmw_uros_ping_agent` bloccante dal callback e di `helene_reserved`; separazione della struttura dei comandi CAN dai topic LED; tracking dello stato slave e TRIP globale; frame STOP e ARM verso gli slave con `armed_gen`; saturazione/rifiuto su tutti i giunti; interlock forza (F0, ΔF_trip, F_abs, età sensore); ingresso consenso fisico.
Slave: macchina a stati con latch e `armed_gen`; frame di stato 50 Hz con `boot_counter`; watchdog in task + ISR indipendente da `g_state`; nessuna lettura/attesa bloccante in ARMED; config e menu solo in MAINTENANCE; saturazione locale e AMAX/VMAX esplicite e riletti; stadio 1 locale su perdita del Master.
Motor: costruttore che scrive VMAX=0 per primo senza passare da posizionamento; mutex SPI con timeout; API di conferma dei registri.
PC: `helene_msgs/JointCommand` e `FwStatus`; gate firmatario; HW interface come relay puro; chiave e permessi; tabella limiti condivisa.

---------------------------------------------------------------------------------------------------

## 11. Decisioni che ti servono (D1-D7)

- **D1 Consenso fisico per il riarmo**: raccomandato obbligatorio, hold-to-run o a impulso; serve cablaggio (pulsante/chiave su GPIO del Master, idealmente anello hardware comune agli slave). Senza, la sicurezza contro nodi con chiave non è più forte della chiave.
- **D2 Policy di coppia**: al boot e allo stadio 2, per giunto, DISABLE o HOLD. Serve il dato meccanico dei giunti 2 e 3 (84:1 e 38:1): cadono per gravità a coppia tolta? Finché non c'è, il default è HOLD con ripetizione di VMAX=0.
- **D3 Percorso MoveIt trajectory controller**: rinunci all'esecuzione di traiettorie via `helene_trajectory_controller`, o chiedi un traduttore traiettoria->velocità dentro il gate?
- **D4 Chiave e provisioning**: dove vive la chiave nel firmware (flash leggibile fisicamente senza secure boot/flash encryption), come si ruota, chi può riflashare (gruppo `dialout`).
- **D5 CAN**: rischio residuo accettato (non autenticato) oppure anello hardware/linea di consenso comune e/o frame autenticati?
- **D6 ΔF massimo ammesso** durante l'inserimento, e `F_abs`; insieme alla velocità di inserimento massima che ne risulta.
- **D7 Hardware di EN**: verifica sullo schema del pull su GPIO16 e della ritenzione dei registri TMC al reset; eventuale modifica hardware.
Aperte tecniche residue: velocità e carico del bus CAN, memoria e tempo di HMAC e di libmicroros con tipi dedicati, comportamento dell'agent con la storia XRCE a 4, ampiezza reale di AMAX e rampe dei giunti 2 e 3.


---------------------------------------------------------------------------------------------------

# 12. Addendum v2.1: approfondimenti, audit Slave completo, failure matrix e test plan aggiornati

Legenda invariata. **[M]** = verificato su un *modello offline del protocollo* (`scratchpad/model/f2b_model.py`, Python con orologio finto): prova le proprietà del **protocollo**, non il firmware.

## 12.1 Nonce/session ID e replay: robustezza e unicità

Risultati del modello **[M]** (tutti ripetibili con `python3 -I f2b_model.py`):
- sessione normale: ARM con 5 zeri validi, poi moto: ok;
- gate morto: nessun comando fresco, la deadline (`t_accept + T_wd`) scade e il firmware passa a LATCHED con nonce nuovo;
- **replay di una sessione intera dopo reset** (boot_counter diverso): 100 % rifiutata, anche ARM e zeri;
- **replay dopo trip** nella stessa boot (nonce ruotato): 100 % rifiutato;
- replay di messaggi già accettati nella sessione attiva: rifiutato (seq non avanza);
- salto di seq: `K` accettato, `K+1` rifiutato; wrap a 2^32 corretto con sottrazione unsigned;
- mittente a 500 µs per 400 messaggi: la deadline non supera mai `t_accept + T_wd` (0,3 s);
- **controesempio** [M]: se il contatore di boot torna uguale **con la stessa chiave** (flash cancellata), il replay viene **accettato**. Da qui la regola (2.4): chiave e contatore nello stesso archivio, chiave ruotata a ogni cancellazione.
Limiti residui, non eliminabili:
1. L'unicità del nonce dipende dalla persistenza del contatore. **[I]** Resistenza di EEPROM/flash a scritture ripetute e comportamento in caso di brownout durante `commit()`: doppio slot con CRC, rilettura, fallimento = restare LATCHED. Un `commit()` in flash blocca la cache su entrambi i core **[I]**: vietato in ARMED.
2. `esp_random()` non è una fonte di entropia affidabile senza radio **[I]**: non ci si appoggia per l'unicità.
3. Chiave nel firmware: leggibile con accesso fisico/seriale (D4).
4. Nonce 64 bit, seq 32 bit, MAC 128 bit: nessuna collisione pratica; non c'è però alcun mezzo di rivelare un nonce **ripetuto** da parte del PC (il gate non sa se il firmware ha ripetuto): è un requisito del firmware, da testare con N boot simulati e dai log di provisioning.

## 12.2 Watchdog indipendente e garanzia di HOLD

Fatti [V] dal codice:
- Slave: `loop()` contiene il failsafe a 19 ms ma anche il parser seriale e chiamate che bloccano (menu con attese fino a 2 s, `delay` fino a 5 s nella calibrazione, homing con `delay(10)` fino a 7,5 s); durante queste, **nessun failsafe** (anche il drenaggio della coda CAN è sospeso, o fatto dentro i menu).
- Slave: `disableCore0WDT()` è chiamato in `setup()`; un task CAN gira su core 0 con un ciclo `delayMicroseconds(5); yield()` (occupa il core 0).
- **Master [V nuova evidenza]**: `ESP32Can.CANWriteFrame` è **bloccante** (`xSemaphoreTake(sem_tx_complete, portMAX_DELAY)` in `CAN.c`) ed è chiamato direttamente da `loop()` (frame di comando, stop, config, richiesta forza). Il semaforo viene rilasciato dagli interrupt di TX/errore. **[I]** Se il controller entra in bus-off (nessun ACK, cavo interrotto, flood) e non arrivano interrupt, il `loop()` del Master può restare bloccato **per sempre**: e con esso, oggi, il watchdog. Nessuna gestione di bus-off trovata nella libreria (`grep` di `bus_off` nullo).
- La coda di ricezione CAN ha 100 elementi; l'ISR ignora il fallimento dell'`xQueueSendToBackFromISR`: una raffica di frame (anche non destinati) può far perdere frame di STOP **[V meccanismo, B soglia]**. Nessun filtro di accettazione hardware (`Dual_Mode` con maschere a 0xFF).

Cosa si può garantire e cosa no:
| Condizione | Garanzia possibile | Come |
|---|---|---|
| `loop()` bloccato, task di sicurezza vivo, bus SPI proprietà del task di sicurezza | **HOLD** (VMAX=0 con coppia) entro T_task | scheduler FreeRTOS preemptive: un task con priorità maggiore preempta qualsiasi busy-loop o `delay`; **non** può preemptare sezioni critiche con interrupt disabilitati né il codice di flash durante una scrittura **[I]** |
| `loop()` bloccato **dentro** una transazione SPI (mutex tenuto) | non garantita | il mutex deve avere tenuta massima e l'accesso SPI dei menu va eliminato in ARMED |
| Scrittura flash in corso (`EEPROM.commit`) | non garantita per decine/centinaia di ms **[I]** | vietare scritture in flash in ARMED |
| Task di sicurezza bloccato o morto | solo **DISABLE** (EN alto) via ISR del timer hardware a finestra | l'ISR non può fare SPI; EN è un singolo GPIO |
| CPU/RTOS completamente bloccati (hard lockup) | né HOLD né DISABLE **assicurati** da software: il WDT dell'ESP32 riavvia il chip, e lo stato di EN al reset dipende dall'hardware (D7). Il TMC mantiene VMAX **[I]** | pull-up esterno su EN (stato = DISABLE) o freno meccanico |
| CAN TX bloccato (Master) | non garantita finché `CANWriteFrame` è chiamato dal task di sicurezza | **il task di sicurezza non deve mai chiamare `CANWriteFrame` bloccante**: usare TX con timeout (`xSemaphoreTake` con timeout o frame in un task dedicato) e gestione esplicita del bus-off (riavvio del controller) |
Conseguenza di progetto *[v2.1]*: (a) **un solo proprietario del bus SPI** del TMC; l'encoder AS5048 condivide `SPI.begin(14,12,13,9)` con il TMC [V], quindi anche le sue letture passano dal proprietario (o da mutex con tenuta limitata) **[B]**: refactoring non banale; (b) per J2/J3 la policy HOLD **non è assicurabile contro un blocco totale**: serve D2 (dato meccanico) e D7 (hardware di EN); (c) il Master non può essere dichiarato "con watchdog indipendente" finché il TX CAN è bloccante.
Altri difetti [V] trovati leggendo `Motor.cpp` (condiviso da Master e Slave, file identico a meno del newline finale): `i_datagram` è dichiarata **senza inizializzazione** in `get_vactual`, `get_xactual` e `send_Data` e poi usata con `|=`: la velocità riportata in telemetria può essere errata, il che rende `get_vactual` ancora meno adatto a provare un arresto; `get_vtarget()` restituisce l'ultimo valore **comandato**, non uno stato misurato, ma è usato nella logica di failsafe dello slave.

## 12.3 Protocollo di stato degli slave: compatibilità e carico CAN

Fatti [V]: CAN a **200 kbps** (Master e Slave); ID in uso: comandi `2..6` (Master -> slave), stato slave -> Master `11..15` (8 byte: angolo `long` + velocità `long`), richiesta forza `0x20` con risposta, config `21..27`, risposta config `27`; ciclo di 19 ms; tx dello slave con **un solo buffer** (`g_tx_frame_slave2master_send`) condiviso con le risposte di config; gli slave non controllano il DLC dei frame ricevuti (copiano 8 byte).
Carico stimato **[M, calcolo mio]** (frame standard, 47 bit di overhead; 8 byte = 111 bit nominali, fino a ~135 con stuffing; a 200 kbps 0,56-0,68 ms/frame): attuale **33 % nominale, 40 % peggiore**; con 5 frame di stato aggiuntivi a 50 Hz **48 % / 58 %**. Non include config, burst di STOP o ritrasmissioni. **Compatibile**, ma:
1. **Priorità (ID)**: STOP/ARM/latch devono avere gli ID **più bassi** (arbitraggio): proposta: `0x01` STOP/ARM broadcast con `armed_gen` (ID minimo, vince l'arbitraggio), `2..6` comandi (esistenti), `11..15` telemetria angolo/velocità (esistente), `20+j` config (esistente), `0x20` forza (esistente), **nuovo** stato slave `0x30+j`. Che `0x01` e `0x30..0x36` siano liberi sul bus reale è **[B]**: nel codice letto non compaiono, ma il bus può avere altri nodi.
2. **Un solo frame di stato per slave** al posto di un secondo frame: riempire i dati già inviati (angolo `long` ma l'AS5048 è a 14 bit: 16 bit bastano; velocità `long` potrebbe richiedere più di 16 bit) **[B: range di velocità non verificato]**. Preferibile un frame aggiuntivo (costo 15 punti percentuali) piuttosto che comprimere la telemetria.
3. Il buffer TX singolo dello slave può **saltare** il frame di stato se il precedente non è partito (flag `send==true`): il frame di stato deve avere il suo buffer o la sua coda, e il Master deve tollerare 1 frame perso ma non `T_s`.
4. La coda RX a 100 elementi e l'assenza di filtri: con 11 frame di sistema per ciclo e raffiche di menu il margine c'è, ma un nodo che inonda il bus fa perdere STOP: il filtro hardware va configurato per ID (accettare solo `{STOP/ARM, cmd mio, config mio}`).
5. **Rilevamento di reset/perdita slave**: `boot_counter` a 8 bit nel frame di stato, aggiornato a ogni boot (persistente o dalla sequenza di boot); mancanza del frame > `T_s` o `boot_counter` cambiato = TRIP globale. Lo slave non conosce il nonce del PC (nessun segreto sul CAN): protegge da guasti, **non** da un nodo CAN malevolo (D5).
6. Il Master non può far scadere un trip su `CANWriteFrame` bloccante (12.2).

## 12.4 Replay durante una sessione attiva: limiti

Cosa il protocollo **garantisce** [M]: un messaggio accettato non può essere accettato di nuovo; un messaggio più vecchio di `T_fresh` rispetto all'emissione dello status da cui deriva l'eco non è accettato; la deadline non si sposta oltre `t_accept + T_wd`.
Cosa **non** garantisce:
1. **Ritardo bounded, non nullo**: un messaggio valido catturato con l'originale soppresso (perdita o attacco) è accettato fino a `T_fresh` dopo (modello: 100 ms accettato, 400 ms rifiutato). Il comando è quindi al peggio `T_fresh` più vecchio: `T_fresh` entra nel budget di arresto e nel ΔF.
2. **Reordering nella finestra K**: messaggi con seq `last+1..last+K` possono arrivare in ordine diverso; quelli con seq inferiore all'ultimo accettato vengono rifiutati, e in questo caso si perde un comando valido (disponibilità).
3. **Status non autenticato**: un nodo può falsificare `FwStatus` verso il gate (eco non emessa -> rifiutata; eco vera inoltrata -> ok). Effetto massimo: trip (disponibilità), non moto.
4. **Chi ha la chiave** può generare messaggi freschi nuovi: nessun protocollo lo impedisce.
5. L'età misurata è un **limite superiore** dell'età reale solo se il gate legge `FwStatus` dallo **stesso agent** e non da una cache; va verificato che il gate non riusi eco più vecchie quando lo status si ferma (deve smettere di firmare: regola del gate **[da implementare]**).
6. Dentro la sessione non c'è rinnovo del nonce: per limitare la finestra di rischio si può imporre un **rekey periodico** (trip controllato) ogni N ore: opzionale, non progettato.

## 12.5 Audit completo del firmware Slave: ogni percorso che muove o abilita il motore

File letti per intero nelle parti rilevanti: `Helene_ESP_Slave/src/main.cpp` (1607 righe; `grep` di tutte le chiamate a `tmc.*`, lettura integrale di `setup`, `loop`, `this_axis_do_Nullpunktfahrt`, dei callback SCPI di movimento/config e dei punti di invio CAN), `Motor.cpp`. **Non ho letto riga per riga i circa 700 righe di testo dei menu di calibrazione/stampa**, ma ho verificato con `grep` che **in tutto il file** non ci sono altre chiamate a `set_velocity`, `set_position`, `set_maxspeed`, `enable_motor`, `disable_motor` oltre a quelle in tabella (`set_position` e `set_maxspeed` non sono mai chiamate [V grep]). Per questo la tabella copre tutti i percorsi dei **motori locali** e tutti i percorsi che **inviano frame CAN** (che a loro volta comandano altri nodi).

| # | Percorso (riga) | Cosa fa | Subordinato alla FSM/consenso oggi? | Requisito v2.1 |
|---|---|---|---|---|
| S1 | `setup()` ~185: `disable_motor()` | EN alto a inizio setup (dopo il costruttore globale `Motor`, che porta EN alto per primo) | n/a (azione sicura) | confermato |
| S2 | `setup()` ~312-316: `enable_motor()` **incondizionato** + `set_current` + `set_acceleration` (J2/J3) | abilita la coppia a ogni boot dopo i ritardi scalati per giunto | **No**. Il costruttore ha scritto XACTUAL=0, XTARGET=0, RAMPMODE=0 [V], quindi senza comandi non c'è moto; a boot il motore è in tenuta | in BOOT: enable solo con policy D2; VMAX=0 per primo; mai prima di LATCHED |
| S3 | `setup()`: **nessuna chiamata a homing** [V] | il flag EEPROM `g_enable_Nullpunktfahrt` abilita solo la risposta allo stato 2; lo slave **non** fa homing al boot (a differenza del Master) | n/a | correzione al v2/revisione: l'homing al boot è solo del Master |
| S4 | `loop()` ~357 `case 0` `set_velocity(0)` | stop | n/a (sicura) | resta; diventa STOP latched |
| S5 | `loop()` ~360 `case 1` `set_velocity(g_target_velocity)` | **muove** su qualunque frame con `MsgID == g_this_joint` e `operation_ident==1`: nessuna autenticazione, nessun DLC check, nessuna saturazione, nessuna freschezza oltre ai 300 ms | **No** | accettare solo in ARMED con `armed_gen` e contatore; saturare; DLC==8 |
| S6 | `loop()` ~363-369 `case 2` | homing locale (PID, fino a 7,5 s, `delay(10)`) se flag=1; altrimenti stop | **No**; muove e blocca il failsafe | solo in MAINTENANCE con consenso; mai in ARMED |
| S7 | `loop()` default (stati ≥3) | `set_velocity(0)` ma disattiva il failsafe (condizione `g_state==0\|\|1`) | **No** | failsafe indipendente da `g_state` |
| S8 | `loop()` ~440 CAN config op 2 / op 3 | `disable_motor` / **`enable_motor`** | **No**: qualunque nodo CAN riabilita la coppia | solo MAINTENANCE |
| S9 | op 7 | homing locale | **No** | solo MAINTENANCE |
| S10 | op 1 | scrive offset AS5048 in EEPROM e `setZeroPosition` **a caldo** | **No**: cambia il riferimento dell'angolo (feedback verso il PC) senza movimento | solo MAINTENANCE; incremento di un `calibration_epoch` nel frame di stato |
| S11 | op 4/5 | riscrive il flag di homing in EEPROM (con `commit`) | **No**; il commit blocca la cache di flash [I] | solo MAINTENANCE |
| S12 | failsafe ~449-455 | `set_velocity(0)` se vtarget≠0 | n/a | spostare in task indipendente |
| S13 | Serial/SCPI ~490 (115200, **nessuno stato**): `scpi_do_nullpunktfahrt` (homing locale **o** frame CAN op 7 a un altro giunto, anche al Master ID 21), `scpi_setzenullpunktfahrt` (op 4/5), `caljoint` (`disable_motor`, `delay`, `enable_motor`), set/get calvalue, `setPowerstateofJoint` (op 2/3 a qualunque giunto) | l'USB di **ogni slave** è una console che può muovere il proprio asse e **comandare gli altri nodi** via CAN | **No** | menu solo in MAINTENANCE e non bloccanti; in ARMED la seriale viene scartata senza parsing |
| S14 | `canwriteframe_Task` (core 0) | invia i frame accodati (stato, risposte di config, comandi dei menu): `CANWriteFrame` bloccante | n/a | resta nel task dedicato; il task di sicurezza non lo usa |
| S15 | `get_vactual` con `i_datagram` non inizializzata | dato di velocità inaffidabile | n/a | correggere; non usare come prova di arresto |
| S16 | Reset/ritenzione registri TMC | **[I]** dipende dall'hardware (D7) | n/a | vedi D7 |
Esito: **nessun percorso dello Slave che comandi movimento o abiliti i motori è oggi subordinato a una FSM o a un consenso** (S2, S5-S11, S13 sono tutti non subordinati). Non ho trovato percorsi nascosti ulteriori nel file, ma le parti non lette riga per riga (testi di menu) restano da rileggere in fase di implementazione con la stessa `grep` come controllo di regressione (test statico: elenco delle chiamate a `tmc.*` e a `CANWriteFrame` deve coincidere con la tabella).
Nuovi percorsi dal lato Master emersi in questa lettura (si aggiungono a quelli del v2): `CANWriteFrame` bloccante nel `loop()`; assenza di gestione bus-off; coda RX senza filtro.

## 12.6 Failure matrix: righe aggiunte/modificate (v2.1)

| # | Guasto | Esito atteso | Stato prova |
|---|---|---|---|
| 5 (mod.) | Replay di bag con ARM valido dopo trip/reset | rifiutato | **[M]** protocollo; firmware [B] |
| 26 | Replay con contatore di boot azzerato e **stessa chiave** | accettato: va prevenuto con rotazione della chiave | **[M]** controesempio; requisito D4 |
| 27 | `commit()` EEPROM durante ARMED (op 1/4/5 o menu) | vietato; altrimenti stall della cache [I] | statico + banco |
| 28 | Slave bloccato in menu seriale/homing con motore in moto | watchdog indipendente (task+ISR) e menu disattivi in ARMED | banco |
| 29 | `CANWriteFrame` bloccante del Master in bus-off | task di sicurezza non lo usa; riavvio controller; trip | banco (CAN scollegato) |
| 30 | Raffica CAN che satura la coda RX (100) | filtro hw per ID; STOP/ARM con ID minimo | banco con generatore |
| 31 | Frame CAN di comando con DLC < 8 | rifiutato | host |
| 32 | Console USB dello slave durante ARMED | seriale scartata; nessun frame CAN generato dai menu | banco |
| 33 | `get_vactual` con registro non inizializzato | non usato come prova di arresto; fix | statico |
| 34 | Messaggio valido catturato e ritardato di <T_fresh | accettato (limite dichiarato, bounded) | **[M]** |
| 35 | Hard lockup della CPU con J2/J3 sotto gravità | **non garantito** né HOLD né DISABLE da software | D2, D7 |

## 12.7 Piano di test: integrazioni (nessun motore alimentato)

- **G0 (host)**: portare `f2b_model.py` a test di conformità del vero codice di validazione (stesso vettore di test, orologio finto); aggiungere: nonce non ripetuto su N=10^5 boot simulati con persistenza a doppio slot e guasto in mezzo alla scrittura; DLC; limiti.
- **G0 (statico)**: regola di CI sul firmware Slave/Master: l'elenco di `tmc.set_velocity|enable_motor|disable_motor|EEPROM.commit|CANWriteFrame` deve coincidere con una lista approvata (tabella 12.5); fallisce se compaiono nuove chiamate.
- **G2 (banco, motori scollegati)**: oltre alla matrice: (a) TX CAN del Master con bus scollegato e con un solo nodo (bus-off): il task di sicurezza deve ancora scrivere EN/VMAX; (b) raffica CAN a 90 % del bus: il frame STOP con ID minimo arriva; (c) `commit()` durante ARMED vietato e contatore di stalli misurato con logic analyzer in LATCHED; (d) misura reale del carico CAN e della latenza dello stato slave; (e) misura di ISR/task di sicurezza sotto stress dei menu seriali.
- **Non eseguibile senza motori alimentati** (resta aperto, non proposto): T_ramp reale, distanza di arresto, comportamento di HOLD sotto gravità di J2/J3, ΔF dinamico.

## 12.8 Valutazione netta

**F2b v2.1 NON è pronto per passare all'implementazione del firmware.**
Motivi bloccanti (nessuno è risolvibile solo scrivendo codice):
1. **Architettura SPI/CAN da definire prima**: il task di sicurezza deve possedere il bus SPI (condiviso con l'encoder) e il Master non può avere `CANWriteFrame` bloccante nel percorso di sicurezza; richiede un refactoring del Master e degli slave, e uno spike di fattibilità **[B]**.
2. **L'HOLD non è garantibile in ogni caso**: contro un blocco totale resta solo l'hardware. Decisioni **D2** (comportamento meccanico di J2/J3) e **D7** (stato di EN al reset, ritenzione registri TMC) sono prerequisiti.
3. **Provisioning/unicità del nonce**: **D4** (chiave, persistenza, rotazione dopo cancellazione flash) va deciso; senza, il replay dopo reset non è chiuso (controesempio [M]).
4. **Consenso fisico (D1) e CAN non autenticato (D5)**: senza un consenso hardware, nessuno slave ha una barriera contro un nodo CAN malevolo.
5. **Dipendenze [B] non misurate**: costo di HMAC, libmicroros con tipi dedicati, memoria, latenze, carico CAN reale, storia XRCE.
Cosa **può** partire subito senza rischi (senza firmware): le definizioni dei messaggi in `helene_msgs`, il nucleo di validazione portabile con test host (il modello è un punto di partenza), la tabella unica dei limiti, il gate firmatario con firmware simulato, la regola statica di CI.
Verificato in questa sessione: tutto ciò che è marcato **[V]** e **[M]**; non verificati: tutto ciò che è marcato **[I]** e **[B]**.


---------------------------------------------------------------------------------------------------

# 13. v2.2: chiusure di progetto senza hardware, modello esteso, e ciò che manca

Obiettivo: portare il progetto al limite di ciò che si può fare **senza** firmware, hardware o informazioni da fuori. Legenda invariata; **[M2]** = verificato nel modello esteso `scratchpad/model/f2b_model2.py` (prova il protocollo, non il firmware). Tutti i valori numerici di parametri qui sotto sono **candidati non misurati** e non vanno usati come dati.

## 13.1 Nuove prove offline [M2] (20 controlli, tutti PASS)
- **A1** contatore di boot persistente a doppio slot con CRC: 5000 prove con crash casuale dopo 0-3 parole scritte, nessuna ripetizione né regressione del contatore (2551 valori distinti usati).
- **A2** archivio illeggibile/corrotto: nessun nonce emesso, il Master resta LATCHED senza ARM.
- **B1** reset di uno slave durante ARMED: TRIP globale al primo ciclo di stato successivo (14 ms nel modello) e nessun asse con velocità ≠ 0 dopo 40 ms dal trip.
- **B2-B8** FSM slave: rifiuta CMD senza ARM; rifiuta ARM con `armed_gen`=0; rifiuta CMD con `gen` sbagliato, contatore duplicato o con salto >4; accetta CMD valido; il watchdog locale scatta senza frame.
- **C1-C2** regola del gate: non firma con status più vecchio di T_status o se LOCKED.
- **D1** fuzz di 20 000 giri: nessun messaggio mutato (nonce, seq, eco, flag, velocità, MAC) viene accettato.
- Stime dal modello: falsi trip da perdita di frame di stato a T_S=60 ms (3 cicli): 0 a p=0,1 % e 1 %; 1e-4 per ciclo a p=5 % (perdita reale **[B]**). Probabilità di resync fallita con K=8: 1e-18 (p=1 %) e 2e-12 (p=5 %).
- Budget di arresto con valori ipotetici: `T_stop ≈ T_wd + T_task + T_can + T_ramp` (+`T_fresh` se il comando era già vecchio). Con T_wd=300 ms: ≈ 0,41 s (+0,15); con 150 ms: ≈ 0,26 s (+0,10); con 100 ms: ≈ 0,21 s (+0,08), assumendo `T_ramp`=100 ms **ipotetico**. `T_ramp` reale è **il** dato mancante.
- Baseline statica: `scratchpad/model/baseline_calls.txt` elenca (81 righe) tutte le chiamate a `set_velocity`, `enable/disable_motor`, `EEPROM.commit/write`, `CANWriteFrame`, `rclc_subscription_init`, `rmw_uros_ping`, `disableCore*`, `xTaskCreate*` nei tre file; è l'elenco di riferimento per la regola di CI (12.7).

## 13.2 Chiusure di progetto dei problemi residui

**Chiusura 1, SPI e task di sicurezza (era: "refactoring non banale")**. Architettura: un **motor service task** (priorità > `loop`) è l'**unico** a toccare SPI. Il `loop()` e i callback non chiamano più `Motor::*` né `AS5048A`: scrivono nel *mailbox* (ultimo valore, non coda) `{v_target[j], gen, mode}` e leggono uno *snapshot* `{angle, vactual, stato driver}` aggiornato dal task a frequenza fissa (candidato 200 Hz). Il task applica: validazione di `gen`/stato FSM, saturazione, rampa, scrittura VMAX, lettura encoder, controllo di fermo e policy S2. Conseguenze: il watchdog e lo stadio 1 vivono nello stesso task del proprietario dello SPI (nessun mutex da contendere); `send_Data` dura circa dieci microsecondi di trasferimento a 4 MHz **[V clock nel codice, durata mia stima]**, quindi un ciclo completo di scritture per giunto è ampiamente sotto 1 ms **[B misura]**. Pre-requisito di fattibilità: l'AS5048 condivide il bus **[V]**, quindi anche la lettura encoder passa da lì (accettato dal progetto). *Ancora da misurare*: jitter reale del task con micro-ROS attivo (solo Master) **[B]**.

**Chiusura 2, CAN TX bloccante del Master**. La libreria `lib/ESP32CAN/CAN.c` è nella cartella `lib` del Master (modificabile in fase di implementazione). Progetto: (a) `CAN_write_frame` con **timeout** (candidato 5 ms) e **abort della trasmissione** al timeout **[I: registri del controller da datasheet]**; (b) rilevazione di **bus-off** dallo stato del controller e **riavvio** dopo un ritardo; (c) i frame **STOP/ARM e CMD** partono da un `can_tx_task` dedicato con coda a priorità, mai dal `loop()` né dal task di sicurezza; (d) **la sicurezza non dipende dalla consegna dello STOP**: gli slave hanno il proprio watchdog (13.4) e il Master li dichiara persi dopo T_S. Così un bus morto ferma comunque ogni slave senza bisogno del Master.

**Chiusura 3, protocolli CAN byte per byte** (ID fissi; CRC-8 solo per rilevare corruzione, non autentica):
| ID | Frame | Byte (DLC 8) |
|---|---|---|
| `0x001` | STOP/ARM broadcast | b0 tipo (1=STOP, 2=ARM_OPEN), b1 `armed_gen`, b2 ctr, b3 `mode`, b4-5 0, b6 0, b7 CRC-8 |
| `0x002..0x006` | CMD slave j | b0 op (0=stop, 1=run), b1 `armed_gen`, b2 ctr, b3 `mode`, b4-b7 `int32` velocità (stesso offset del `long` attuale) |
| `0x30+j` | STATO slave j | b0 `boot_counter`, b1 stato(4 bit)\|fault(4 bit), b2 eco ctr, b3 `armed_gen`, b4-5 angolo `int16`, b6 `calib_epoch`, b7 CRC-8 |
| esistenti | telemetria `11..15`, config `20+j`, forza `0x20` | invariati; config accettata solo in MAINTENANCE |
Il layout dei CMD mantiene `op` a b0 e la velocità a b4-b7 come oggi; **non è retrocompatibile** per la semantica (b1-b3 oggi sono `reserved` e LED): Master e slave vanno aggiornati insieme, con un byte di versione nel frame di stato; un nuovo Master con slave vecchi viene rilevato (stato mancante) e porta a TRIP. Verifica che `0x001` e `0x30..0x36` siano liberi sul bus: **[B]**.

**Chiusura 4, messaggi ROS** (a dimensione fissa, solo interi):
```
# helene_msgs/msg/JointCommand.msg
uint64 nonce
uint32 seq
uint32 echo
uint8  mode        # 0 JOG, 1 INSERTION
uint8  flags       # bit0 ARM, bit1 STOP
int32[6] velocity_urad_s
uint8[16] mac
# helene_msgs/msg/FwStatus.msg
uint32 boot_id
uint64 nonce
uint32 cycle
uint32 last_seq
uint8  state       # 0 BOOT 1 LATCHED 2 ARMING 3 ARMED 4 TRIP_S1 5 TRIP_S2 6 MAINT
uint8  trip_cause
uint8  slave_armed_mask
uint8  slave_alive_mask
uint8  consent
uint8  proto_ver
```
Il MAC è HMAC-SHA256 troncato a 128 bit su `nonce‖seq‖echo‖mode‖flags‖velocity` in little-endian canonico. Che gli array a lunghezza fissa e `uint64` siano gestiti dalla build micro-ROS e che la dimensione resti sotto una MTU è **[I/B]**.

**Chiusura 5, FSM come tabelle di transizione** (le guardie sono quelle del modello):
- **Master**: `BOOT --(VMAX=0 scritto, archivio nonce ok)--> LATCHED`; `BOOT --(archivio illeggibile)--> LATCHED_NO_ARM`; `LATCHED --(ARM valido ∧ consent ∧ 5 CMD zero consecutivi validi in ≥100 ms ∧ slave_alive_mask=tutti ∧ slave_armed_mask=tutti ARM_ACK)--> ARMED`; `ARMED --(deadline ∨ N rifiuti ∨ limite ∨ slave perso/resettato/non ARMED ∨ forza ∨ config in ARMED ∨ STOP ∨ bus-off CAN)--> TRIP_S1`; `TRIP_S1 --(fermo da encoder entro T_ramp+margine)--> LATCHED` con nonce nuovo e `armed_gen+1`; `TRIP_S1 --(moto residuo ∨ slave non risponde)--> TRIP_S2`; `TRIP_S2 --(policy giunto applicata, fermo)--> LATCHED`; `LATCHED --(consent in MAINT al boot)--> MAINT`; `MAINT --reset--> BOOT`.
- **Slave**: `BOOT → LATCHED (boot_counter++)`; `LATCHED --(ARM_OPEN con gen≠0 ∧ consent locale se cablato)--> ARMED`; `ARMED --(STOP ∨ T_slave senza CMD validi ∨ gen cambiato ∨ ctr non avanza)--> STOP_S1 → LATCHED`; `MAINT` come sopra; **nessuna transizione verso ARMED da frame di config o seriale**.
- **Gate**: `LOCKED --(heartbeat monitor ≥2 s ∧ FwStatus più giovane di T_status ∧ state=LATCHED ∧ consent=1 ∧ ~/rearm)--> ARMING_SENT --(state=ARMED)--> ARMED`; `ARMED --(heartbeat perso ∨ FwStatus più vecchio di T_status ∨ state≠ARMED ∨ lock)--> LOCKED`. Regola: il gate **non firma nulla** se non in ARMING_SENT/ARMED e con status fresco. Ogni `~/rearm` ha un limite di frequenza.

**Chiusura 6, parametri candidati con derivazione** (da fissare solo dopo G2; **tutti non misurati**):
| Parametro | Candidato | Derivazione |
|---|---|---|
| `T_wd` (Master, ultimo CMD accettato → S1) | 150 ms | ≥ 3 periodi di comando a 100 Hz + jitter misurato; deve stare sotto il budget di arresto e sopra il p99,99 di latenza **[B]** |
| `T_fresh` (età eco) | 100 ms | RTT massimo misurato + margine; contribuisce al budget solo come ritardo di un comando già vecchio |
| `K` (finestra seq) | 8 | perdita massima consecutiva misurata; con p=1 % la probabilità di fallire il resync è trascurabile (modello) |
| `T_S` (slave perso) | 60 ms | 3 cicli di stato a 19 ms; falsi trip trascurabili per p≤1 % (modello) |
| `T_slave` (watchdog locale slave) | 120 ms | 2× periodo comando Master + CAN; oggi 300 ms |
| `M` zeri di ARM / `T_arm` | 5 / 100 ms | evita ARM da un singolo messaggio |
| campionamento service task | 200 Hz | un ciclo SPI completo ≪ 5 ms **[B]** |
| `ε` e finestra del controllo di fermo | da encoder | 14 bit ≈ 0,022° per tick; soglia da misura del rumore **[B]** |
| `T_status` (gate) | 100 ms | stessa scala di `T_fresh` |

**Chiusura 7, chiave e provisioning (progetto)**. Generazione sul PC con `os.urandom(32)`, file `0600` dell'utente del robot, mai nel repository. Provisioning nel firmware solo in MAINT con consenso, tramite un comando che scrive **chiave e contatore azzerato nello stesso settore** (operazione atomica a doppio slot); la chiave non è mai rilegibile via comando. Regola: ogni cancellazione della flash o riflash completo → **nuova chiave** (il modello mostra il replay con stessa chiave e contatore azzerato). Rotazione periodica opzionale (rekey = trip controllato). *Mancano*: se il modulo ESP32 supporta secure boot/flash encryption, partizione NVS, e chi può accedere alla seriale (D4).

**Chiusura 8, regole del gate e del relay** già in 13.2/5; in più: il gate non riusa un `FwStatus` più vecchio di `T_status`; il relay inoltra solo messaggi con `nonce` pari all'ultimo status visto; il relay non genera né modifica messaggi.

**Chiusura 9, ΔF** (formula e interlock, senza dati): `v_ins ≤ ΔF_max / (k_max · T_stop_worst)`, con `T_stop_worst = T_fresh + T_wd + T_task + T_can + T_ramp` perché un comando già vecchio vale fino a `T_fresh` di moto in più. Interlock nel Master: cattura `F0` all'ingresso in INSERTION, TRIP se `|F−F0| > ΔF_trip` o `|F| > F_abs` o dato di forza più vecchio di `T_force` (candidato 3 cicli); la richiesta di forza è già ciclica a 19 ms **[V]**. Non determinabili offline: `ΔF_max`, `F_abs`, `k_max`, scala e rumore del sensore, `T_ramp`.

**Chiusura 10, regola statica di CI**. Test: estrarre con `grep` le chiamate di `baseline_calls.txt` e confrontarle con una lista approvata per file e riga di contesto; qualunque nuova chiamata a `set_velocity`/`enable_motor`/`CANWriteFrame`/`EEPROM.commit` fuori dalle funzioni approvate (service task, can_tx_task, MAINT) fa fallire la build.

## 13.3 Failure matrix: ulteriori righe
| # | Guasto | Esito atteso | Prova |
|---|---|---|---|
| 36 | Crash di alimentazione durante la scrittura del contatore di boot | nessuna ripetizione di nonce; altrimenti LATCHED_NO_ARM | **[M2 A1-A2]** |
| 37 | Slave resettato durante ARMED | TRIP globale, nessun moto dopo | **[M2 B1]**; firmware [B] |
| 38 | CMD con `gen` vecchio, ctr duplicato o salto | rifiutato | **[M2 B4-B7]** |
| 39 | Frame di stato perso (≤2 consecutivi) | nessun trip; 3 consecutivi → trip | **[M2]** per p≤1 %; perdita reale [B] |
| 40 | Gate con status vecchio | non firma | **[M2 C1]** |
| 41 | Mutazione di qualunque campo del messaggio | rifiutata | **[M2 D1]** (20 000 giri) |
| 42 | TX CAN del Master bloccato in bus-off | can_tx_task con timeout, riavvio; slave in S1 da soli | progetto; prova [B] |
| 43 | Nuova chiamata a `tmc.*`/`EEPROM.commit` fuori dal perimetro | build fallita (CI) | statica |

## 13.4 Piano di test: cosa si può fare ora, cosa dopo
**Ora (host, nessun hardware)**: portare `f2b_model.py` e `f2b_model2.py` a *vettori di test condivisi* (JSON) che il codice reale dovrà superare; implementare la regola statica di CI come script; scrivere i `.msg` e la libreria di validazione portabile solo come specifica di test (non nel firmware). **G1**: gate e relay con firmware simulato. **G2 (richiede accesso a bench, motori scollegati)**: tutte le misure di 13.2/6; spike di fattibilità di SPI-owner e CAN-TX non bloccante sul Master. **Oltre G4**: tutto ciò che richiede moto reale (non proposto).

## 13.5 Cosa resta indeterminabile da qui: voce per voce

**Informazioni hardware**
| # | Mancante | Perché blocca |
|---|---|---|
| H1 | Schema elettrico: pull-up/down su EN (GPIO16) e sul reset; alimentazione del TMC (VM) rispetto a quella degli ESP | decide se un reset dell'ESP lascia il motore in moto o disabilitato; senza, lo stato al reset e al lockup è sconosciuto (D7) |
| H2 | Modello esatto del driver TMC (5160? codice usa registri compatibili), versione e datasheet | confermare AMAX/VMAX a 16/23 bit, comportamento in velocità, ritenzione registri; ora tutto [I] |
| H3 | Dati meccanici J2/J3 (84:1 e 38:1): reversibilità, coppia di gravità, presenza di freni | decide se togliere coppia è sicuro (D2) e se HOLD è l'unico stato ammesso |
| H4 | Rampe reali e velocità/accelerazioni massime ammesse per ogni giunto | senza `T_ramp` non si chiudono budget di arresto, `v_ins` e parametri |
| H5 | Sensore di forza: modello, range, risoluzione, rumore, rate effettivo, rigidezza di contatto `k_max` | ΔF e interlock non sono dimensionabili |
| H6 | Topologia del CAN: nodi presenti, terminazioni, ID realmente liberi (`0x001`, `0x30..0x36`), velocità reale | conferma del carico e dei frame nuovi |
| H7 | Modulo ESP32: dimensione flash, partizioni, NVS presente, supporto secure boot/flash encryption, fusibili | persistenza del contatore e protezione della chiave |
| H8 | Circuito di auto-reset USB-seriale (DTR/RTS) sul Master e sugli slave | stabilire se il riavvio dell'agent resetta il Master |
| H9 | Hardware di consenso/E-stop: GPIO disponibili, cablaggio, contattori/STO sul driver | senza consenso fisico il riarmo resta solo software (D1) |
| H10 | Strumenti disponibili: logic analyzer, scope, analizzatore CAN, sonda di corrente, sensori di moto indipendenti | tutta la sezione di verifica dell'arresto reale |
| H11 | Possibilità di aggiungere messaggi dedicati alla libreria micro-ROS e versione dell'agent; budget di memoria del Master | tipi dedicati, MTU, storia XRCE |

**Decisioni**
| # | Decisione | Perché blocca |
|---|---|---|
| D1 | Riarmo con consenso fisico obbligatorio | determina FSM, cablaggio e firmware |
| D2 | Policy di coppia per giunto (boot e S2) | cambia FSM e rischio per J2/J3 |
| D3 | MoveIt trajectory controller: rinunciare o tradurre nel gate | cambia il percorso di comando |
| D4 | Provisioning chiave, persistenza, chi può riflashare | senza, il replay dopo reset non è chiuso |
| D5 | CAN non autenticato: rischio accettato o anello hardware | sicurezza degli slave |
| D6 | `ΔF_max`, `F_abs` | fissano `v_ins` e interlock |
| D7 | Intervento hardware su EN e sul reset | prerequisito di H1 |
| D8 | Valore massimo accettabile di `T_stop` (distanza/tempo) | scelta di `T_wd`, `T_fresh` |
| D9 | Dismissione o limitazione della console SCPI USB degli slave in produzione | superficie di moto fuori dalla FSM |
| D10 | Autorizzazione e finestra di tempo per le prove a banco G2 (motori scollegati) | tutte le misure [B] |
| D11 | Se e quando valutare prove con motori alimentati | fuori dal perimetro attuale; non proposto |

## 13.6 Valutazione netta aggiornata
Dal nostro lato il progetto è stato portato al limite: protocollo, nonce/persistenza, FSM, protocolli CAN byte per byte, architettura SPI/CAN, parametri candidati, regola di CI e 20 controlli offline, tutti passati. **Non è pronto per implementare il firmware** perché restano bloccanti H1, H2, H3, H4, H5 (per l'inserimento), H7, H9 e le decisioni D1, D2, D4, D7, D8, D10. Le parti **già implementabili senza di essi** (host): i `.msg`, la libreria di validazione e i vettori di test condivisi, il gate firmatario con firmware simulato, la regola di CI.
