# PIC_scsgate

Firmware per microcontrollori **Microchip PIC18F26K80** progettato per fungere da gateway intelligente tra il bus domotico **SCS** (BTicino / Legrand) e interfacce esterne seriali/UART (moduli Wi-Fi ESP8266/ESP8285, Raspberry Pi o Arduino).

Progettato per operare su schede interfacciate al bus tramite **optoisolatori (isolamento galvanico)** o moduli Wi-Fi, il firmware gestisce a livello hardware le temporizzazioni critiche, la decodifica, il filtraggio e l'anticollisione del protocollo SCS.

## Connessioni
La scheda è usata anche nel progetto (non mio) "Open-Source Gateway OpenWebNet completo (stack F461)"  che trovate in questo progetto: 
https://githib.com/vincyt28t/OpenOwnGateway   che emula OpenWebNet.

## Caratteristiche principali

* **Gestione fisica del bus SCS:** Ricezione tramite comparatore analogico interno con soglia di riferimento (`cVref`) auto-calibrante o regolabile, e trasmissione con controllo preventivo delle collisioni.
* **Compatibilità multi-piattaforma:** Compilabile per interfacciarsi con **ESP8266** (`_ESP8266`), **ESP8285** (`_ESP8285`), **Raspberry Pi** e **Arduino** (`_RASPBERRY_7`, `_RASPBERRY_8`).
* **Doppia modalità di comunicazione UART:**
  * **Modalità ASCII (`@MA`):** Ideale per debug, monitoraggio e test tramite terminale seriale.
  * **Modalità Esadecimale/Binaria (`@MX`) & Interna (`§`):** Protocollo compatto ad alta efficienza per il dialogo diretto con microcontrollori host.
* **Baudrate dinamico:** Velocità standard a **115200 baud** (8N1), commutabile a runtime da 19200 fino a 2.000.000 baud.
* **Controllo avanzato tapparelle (%):** Calcolo della posizione percentuale basato sul tempo di corsa (fino a 25 tapparelle configurabili), con supporto ai comandi globali (`0xB1`) e salvataggio in EEPROM.
* **Censimento automatico dispositivi:** Rilevamento e mappatura in RAM di attuatori, dimmer, tapparelle, termostati e centrali allarme (fino a 210 indirizzi).
* **Filtraggio pacchetti e Auto-ACK:** Filtri configurabili per escludere messaggi duplicati, ACK (`0xA5`), stati o filtrare specifici byte in inclusione/esclusione.

## Pinout Hardware (PIC18F26K80)

Il microcontrollore opera con oscillatore interno a **64 MHz** (16 MHz + PLL 4x).

| Pin | Porta | Funzione | Descrizione |
| :--- | :--- | :--- | :--- |
| **15** | `RC4` | `SCSTX3` | Uscita trasmissione dati verso il bus SCS |
| **17** | `RC6` | `UART1 TX` | Trasmissione seriale verso host (ESP / Raspberry / Arduino) |
| **18** | `RC7` | `UART1 RX` | Ricezione seriale da host (gestita via interrupt) |
| **22** | `RB1` | `C1INB` | Ingresso analogico differenziale dal bus SCS |
| **26** | `RB5` | `LED_SYS` | LED di stato e diagnostica |
| **27** | `RB6` | `PGC / TX2` | Programmazione ICSP / UART2 TX (debug USB) |
| **28** | `RB7` | `PGD / RX2` | Programmazione ICSP / UART2 RX (debug USB) |

## Struttura del repository

* `ESPSCSGATE.C` / `ESPSCSGATE.H` — Sorgente principale del firmware, macchina a stati dei comandi e logica applicativa.
* `ESPSCSGATE_8266.H` & `SCS_8266.INC` — Definizioni hardware e temporizzazioni per moduli **ESP8266**.
* `ESPSCSGATE_8285.H` & `SCS_8285.INC` — Definizioni hardware e temporizzazioni per moduli **ESP8285**.
* `ESPSCSGATE_RASPY8.H` & `SCS_RASPY8.INC` — Definizioni hardware per **Raspberry Pi** (versioni optoisolate) e **Arduino**.
* `canrepro.inc` — Routine di supporto per l'aggiornamento firmware / bootloader.
* `espscsgate_RASPY_8.mcp` — File di progetto per **Microchip MPLAB IDE**.
* `LIB/` — Librerie di sistema e periferiche utilizzate dal compilatore.
* `BIN/` — File binari `.hex` precompilati pronti per essere caricati sul PIC.

## Principali comandi seriali (`@`)

I comandi verso il gateway iniziano con il carattere `@` (oppure `0xA7` / `§` per il protocollo interno host):

* **Configurazione e Sistema**
  * `@MA` / `@MX` — Imposta modalità **ASCII** (testo) o **HEX** (binaria).
  * `@q` — Restituisce la versione del firmware.
  * `@h` — Mostra la guida completa e la diagnostica di sistema (solo in modalità ASCII).
  * `@E` — Inizializza e resetta la memoria EEPROM ai valori di fabbrica.
  * `@||` — Esegue un reset hardware del microcontrollore.
* **Lettura e Monitoraggio Bus**
  * `@l` — Attiva il log continuo dei telegrammi ricevuti dal bus.
  * `@j` / `@J` — Abilita/disabilita il log continuo come modalità predefinita all'avvio.
  * `@c` — Interrompe il log continuo e torna allo stato idle.
  * `@r` / `@R` — Legge un pacchetto dal buffer (immediato o in attesa).
  * `@b` — Svuota il buffer di ricezione e azzera il contatore degli spike.
  * `@F[0-8]` — Imposta i filtri base (es. esclude doppi, ACK, stati o ignora checksum).
* **Scrittura sul Bus**
  * `@w<val><dest>` — Invia un comando rapido (`0x12`) verso l'indirizzo di destinazione.
  * `@W<len><data>` — Invia un telegramma grezzo di lunghezza `<len>`.
  * `@y<data>` — Invio abbreviato di 4 byte (aggiunge automaticamente `0xA8`, checksum e `0xA3`).
  * `@t<dest>` — Invia una query di stato (`0x15`) al dispositivo `<dest>`.
* **Gestione Dispositivi e Tapparelle**
  * `@D<addr>` — Interroga la tabella dei dispositivi rilevati (`@DFF` resetta la tabella).
  * `@u<addr><pct>` — Posiziona una tapparella calibrata alla percentuale desiderata (`0-100`).
  * `@U<opz>` — Gestione calibrazione tapparelle (`1` = acquisizione tempi, `2` = salva e attiva, `5` = lista, `9` = reset).
* **Taratura Comparatore**
  * `@i` — Calibra automaticamente la tensione di riferimento interna (`Vref`) del comparatore.
  * `@I+` / `@I-` — Aumenta o diminuisce manualmente la soglia `Vref`.

## Compilazione e Programmazione

1. Apri il file `espscsgate_RASPY_8.mcp` con **Microchip MPLAB IDE** (compilatore C18).
2. Nel file `ESPSCSGATE.C` (o nelle opzioni di build del progetto), assicurati che sia definita la macro corretta per la tua scheda target:
   ```c
   #define _ESP8285
   // oppure _ESP8266, _RASPBERRY_7, _RASPBERRY_8
   ```
3. Compila il progetto per ottenere il file `.hex`, oppure utilizza i file già pronti nella cartella `BIN/`.
4. Programma il **PIC18F26K80** tramite programmatore **PICkit** (nota: nelle versioni recenti `MCLRE` è disabilitato per protezione anti-reset, quindi è necessario un programmatore ICSP).

## Avvertenze di sicurezza

> **Attenzione:** Il bus SCS opera a una tensione nominale di **27V DC** con segnale modulato sovrapposto. Non collegare mai direttamente i pin del microcontrollore al bus: utilizzare sempre l'apposita scheda di interfaccia con **optoisolatori** o circuito di disaccoppiamento hardware adeguato.

## Autore e Licenza

* **Autore:** Guido Pagani (2013) — [guidopic.altervista.org](http://altervista.org)
* **Condizioni d'uso:** Software rilasciato senza alcuna garanzia per uso esclusivamente **amatoriale e hobbystico**, con l'obbligo di mantenere in evidenza i riferimenti all'autore. È vietato l'uso commerciale, industriale e la riproduzione (anche parziale) senza il consenso dell'autore.
