# Analisi progetto JetBot ROS: comandi esterni, joystick e controllo MPC

Data analisi: 15 aprile 2026
Workspace: `/home/andreas/dev_ws/workspace`

## Sintesi

Il progetto e' molto "mettibile in mano" per comandi esterni e joystick, perche' il controllo motori e' gia' esposto tramite ROS come servizio `/Motor`. Per un controllo tipo MPC, invece, si puo' fare, ma prima conviene sistemare l'architettura: oggi manca un'interfaccia standard `cmd_vel`, manca odometria reale usata dal sistema, e i nodi esistenti comandano direttamente i motori senza un arbitro centrale.

## Valutazione rapida

| Area | Fattibilita' | Tempo indicativo | Nota |
|---|---:|---:|---|
| Comandi esterni semplici | Alta | 0.5-1 giorno | Puoi gia' chiamare `/Motor` da altri nodi/script |
| Joystick | Alta | 0.5-2 giorni | Esiste gia', ma va ripulito e reso parametrico |
| Interfaccia `cmd_vel` standard | Alta | 1-2 giorni | Passaggio molto consigliato |
| Multiplexer comandi/sicurezza | Alta | 1-3 giorni | Serve se vuoi joystick + autonomia + MPC senza conflitti |
| MPC cinematico base | Media | 3-7 giorni | Possibile se accetti modello semplificato |
| MPC serio con feedback | Media/Bassa finche' manca odometria | 1-3 settimane | Serve stima stato: odom, IMU, encoder o visual odometry |

## Cosa c'e' ora

Il workspace e' ROS 1/catkin, non ROS 2. La parte importante e' `catkin_ws/src/jetbot_ros`.

Il driver basso livello e' `catkin_ws/src/jetbot_ros/scripts/jetbotmini_driver.py`. Questo nodo espone servizi ROS per buzzer, servo, LED e motori. Il servizio motori viene registrato nel driver come `/Motor`.

Il comando reale ai motori avviene nella callback `Motorcallback`, che prende velocita' sinistra/destra, decide la direzione e invia i byte via I2C alla scheda motori all'indirizzo `0x1B`.

Il servizio motori e' definito in `catkin_ws/src/jetbotmini_msgs/srv/Motor.srv` e prende due float: `rightspeed` e `leftspeed`.

Il joystick esiste gia' in `catkin_ws/src/jetbot_ros/scripts/jetbotmini_joy.py`. Si sottoscrive a `/joy` e converte gli assi joystick direttamente in chiamate al servizio `/Motor`.

Il bringup joystick e' in `catkin_ws/src/jetbot_ros/launch/joy_bringup.launch`, che avvia sia `jetbotmini_driver.py` sia il launch joystick.

## Punto debole principale

Il progetto oggi e' funzionale ma poco modulare: ogni comportamento comanda direttamente `/Motor`.

Esempi:

- Il joystick chiama direttamente `/Motor`.
- Il line follower chiama direttamente `/Motor`.
- Il tracker colore fa lo stesso.

Questa architettura va bene per demo e test, ma diventa fragile quando vuoi aggiungere joystick manuale, comandi esterni, autonomia, MPC, stop di emergenza e priorita' fra sorgenti diverse.

Il rischio e' che due nodi chiamino `/Motor` contemporaneamente. Il robot diventa una piccola democrazia di motori: carina in teoria, caotica sulle ruote.

## Comandi esterni

Qui sei messo bene. Oggi puoi implementare comandi esterni in tre modi:

1. Chiamare direttamente il servizio `/Motor`.
2. Creare un nodo che riceve comandi da rete, seriale, MQTT, WebSocket, HTTP, ROS topic, ecc. e poi chiama `/Motor`.
3. Migliore: creare un bridge standard `cmd_vel -> /Motor`.

La soluzione consigliata e' la terza.

Aggiungerei un nodo `cmd_vel_to_motor.py` che:

- sottoscrive `/cmd_vel` come `geometry_msgs/Twist`;
- converte `linear.x` e `angular.z` in velocita' ruota sinistra/destra;
- normalizza in range `[-1.0, 1.0]`;
- chiama `/Motor`;
- manda stop se non riceve comandi entro 0.3-0.5 secondi.

Formula base per robot differenziale:

```text
left  = v - omega * wheel_base / 2.0
right = v + omega * wheel_base / 2.0
```

Poi si scala rispetto a una velocita' massima stimata.

Questo aprirebbe subito compatibilita' con joystick standard ROS, `teleop_twist_keyboard`, navigation stack, MPC, script esterni, simulatori e nodi custom Python/C++.

## Joystick

Il joystick funziona gia', ma lo renderei piu' pulito.

Problemi attuali:

- Gli indici di assi e bottoni sono hardcoded.
- I parametri `linear_speed_limit` e `angular_speed_limit` sono nel launch, ma nel codice non vengono davvero usati in modo robusto.
- Il joystick comanda direttamente `/Motor`, quindi bypassa qualsiasi futura logica di sicurezza o controllo.
- Non c'e' un vero watchdog nel driver motori.
- Non c'e' clamp esplicito sicuro nel driver: se arriva `1.5`, rischia di essere trasformato in PWM oltre 255.

La versione migliore sarebbe:

- `joy_node` pubblica `/joy`;
- `teleop_twist_joy` o un nodo tuo pubblica `/cmd_vel_joy`;
- un `cmd_mux` sceglie tra `/cmd_vel_joy`, `/cmd_vel_external`, `/cmd_vel_mpc`;
- `cmd_vel_to_motor.py` e' l'unico nodo che chiama `/Motor`.

Cosi' il joystick resta sempre disponibile come override manuale.

## Controllo tipo MPC

Si puo' fare, ma ci sono due livelli molto diversi.

### MPC base

Possibile abbastanza rapidamente.

Input:

- target pose o traiettoria;
- stato stimato semplice, anche solo integrando i comandi;
- modello differenziale/unicycle.

Output:

- `linear.x`;
- `angular.z`.

Da li' il bridge `cmd_vel_to_motor.py` manda ai motori.

Questa versione e' buona per simulazione leggera, demo, traiettorie lente, controllo su camera/linea ed esperimenti didattici.

Limite: senza odometria vera, l'MPC "crede" di sapere dove si trova il robot, ma in realta' accumula errore.

### MPC serio

Serve prima aggiungere feedback.

Nel repository c'e' un messaggio `SensorState` con campi encoder in `catkin_ws/src/jetbotmini_msgs/msg/SensorState.msg`, pero' nel driver attuale non ho trovato pubblicazione di encoder/odometria. Il driver pubblica solo batteria su `/voltage`.

Per un MPC robusto servirebbe almeno una di queste fonti:

- encoder ruote letti via I2C, se l'hardware li espone;
- IMU;
- visual odometry;
- marker tracking/camera pose;
- odometria simulata solo per test;
- motion capture o localizzazione esterna.

Senza stato, puoi fare un MPC open-loop o semi-open-loop, ma non sara' affidabile.

## Architettura consigliata

```text
External command / joystick / autonomy / MPC
              |
              v
        cmd_vel topics
              |
              v
        command mux
              |
              v
       /cmd_vel_selected
              |
              v
     cmd_vel_to_motor node
              |
              v
          /Motor service
              |
              v
      jetbotmini_driver.py
              |
              v
          I2C motor board
```

Priorita' consigliate:

| Priorita' | Fonte |
|---:|---|
| 1 | Emergency stop |
| 2 | Joystick manual override |
| 3 | MPC/autonomia |
| 4 | Comandi esterni remoti |
| 5 | Stop/default |

Questo permette di sperimentare senza dover riscrivere tutto ogni volta.

## Modifiche concrete consigliate

1. Aggiungere clamp nel driver motori.
   In `jetbotmini_driver.py`, dentro `Motorcallback`, limitare sempre `leftspeed` e `rightspeed` a `[-1.0, 1.0]`.

2. Aggiungere nodo `cmd_vel_to_motor.py`.
   Sarebbe il ponte fondamentale tra ROS standard e questo robot.

3. Modificare joystick per pubblicare `Twist` invece di chiamare `/Motor`.
   Il codice attuale che converte assi joystick in velocita' ruote diventerebbe generazione di `geometry_msgs/Twist`.

4. Aggiungere watchdog.
   Se non arrivano comandi per 300-500 ms, il nodo manda `Motor(0, 0)`.

5. Aggiungere un command mux.
   Anche semplice in Python: riceve piu' topic, salva timestamp e priorita', pubblica il comando attivo.

6. Solo dopo aggiungere MPC.
   L'MPC dovrebbe pubblicare `/cmd_vel_mpc`, non toccare mai direttamente `/Motor`.

## Stima realistica

| Step | Tempo stimato |
|---|---:|
| Pulizia driver + clamp + stop sicuro | 0.5 giorno |
| `cmd_vel_to_motor.py` | 0.5-1 giorno |
| Joystick via `cmd_vel` | 0.5-1 giorno |
| Launch nuovi e test | 0.5 giorno |
| Command mux base | 1 giorno |
| MPC cinematico base | 2-5 giorni |
| Odometria/stima stato seria | 3-10 giorni, dipende dall'hardware |

## File chiave

- `catkin_ws/src/jetbot_ros/scripts/jetbotmini_driver.py`: driver basso livello, servizi ROS e I2C.
- `catkin_ws/src/jetbot_ros/scripts/jetbotmini_joy.py`: joystick base.
- `catkin_ws/src/jetbot_ros/scripts/jetbotmini_joyfpv.py`: variante joystick FPV.
- `catkin_ws/src/jetbot_ros/scripts/color_line.py`: line following con controllo diretto motori.
- `catkin_ws/src/jetbot_ros/scripts/color_tracker.py`: tracker colore con controllo diretto motori.
- `catkin_ws/src/jetbotmini_msgs/srv/Motor.srv`: definizione servizio motori.
- `catkin_ws/src/jetbot_ros/launch/joy_bringup.launch`: avvio driver + joystick.
- `catkin_ws/src/jetbot_ros/launch/jetbotmini_joy.launch`: avvio `joy_node` + teleop.

## Verdetto

Il progetto e' un buon punto di partenza per sperimentare. Non e' ancora una piattaforma di controllo modulare, ma e' abbastanza semplice da trasformare bene.

La raccomandazione e': non partire scrivendo subito MPC dentro il driver. Prima metti uno strato `cmd_vel`, un mux e uno stop sicuro. Dopo quello, joystick, comandi esterni e MPC diventano tutti client puliti dello stesso sistema. Questo e' il punto in cui il robot smette di essere una demo scriptata e diventa davvero una piattaforma controllabile.
