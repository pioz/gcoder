# gcoder — design

Data: 2026-11-26

## Intento

Un tool da riga di comando che, dati il modello del pezzo grezzo (com'è montato
sulla CNC) e il modello del pezzo finito, calcola da solo i percorsi utensile e
scrive il gcode per passare dall'uno all'altro. Un player 3D permette di
verificare la lavorazione prima di eseguirla.

Caso d'uso iniziale: modificare, tagliare e forare piastre in carbonio per
mini4wd (categoria open class). Sono pezzi piatti (1,5–3 mm), già sagomati e
forati, disegnati in Fusion 360. Un pezzo rovinato costa, una fresa rotta pure:
per questo la verifica prima del taglio conta quanto il gcode.

## Obiettivi

- Input: un `conf.yml` + un file modello. Output: un file gcode per GRBL.
- I percorsi sono generati dal tool, senza CAM esterno.
- Lavorazioni 2.5D: fori, asole, tasche, tagli/rifili di contorno.
- Zero macchina facile: coincide con l'origine del design in Fusion.
- Ingombri di fissaggio (viti, staffe) modellati come corpi: la fresa li evita.
- `--view`: simulazione con asportazione reale del materiale, play/pausa, barra
  di avanzamento trascinabile avanti e indietro, controllo velocità, confronto
  finale col pezzo finito.

## Non obiettivi (v1)

- Fresatura 3D di superfici, smussi, raccordi verticali, svasature con frese a V.
- Più utensili / cambio utensile. Una sola fresa cilindrica a testa piatta.
- Lavorazione su due lati (ribaltamento del pezzo).
- Ponticelli (tabs) di tenuta.
- Svuotamento completo dello scarto passante (finestre, sfridi dei rifili).
- Strategie avanzate (adaptive clearing, trocoidale), calcolo di avanzamenti.
- Archi G2/G3 sui profili generici (solo su fori tondi); il resto è a
  segmenti G1.
- Invio del gcode alla macchina.

## Anti-obiettivi

Il tool fallisce nel suo scopo, anche se "funziona", se:

- genera gcode che intacca il pezzo finito o urta un ingombro senza dirlo;
- lascia materiale non asportato senza segnalarlo;
- devia o salta lavorazioni in silenzio. Nel dubbio si ferma con un errore
  che spiega cosa e dove.

## Decisioni prese con l'utente

- Lavorazioni 2.5D. Controller GRBL, millimetri.
- **Tutto in C.**
- Modelli da Fusion 360 in **un unico file 3MF** con più corpi, indicati per
  nome nel config. STL separati restano supportati.
- Lo zero si porta a mano con la fresa sul punto di riferimento.
  Zero XY = origine del design Fusion. Ingombri = corpi aggiuntivi nel modello.
- Simulazione con asportazione reale del materiale.
- Sfridi: sola contornatura con avviso ("per il momento").
- Codice, commenti e messaggi in inglese (`AGENTS.md`).

## 3MF di Fusion: verificato

Su un file reale esportato dall'utente (`tests/data/fusion_naming.3mf`, tre
corpi `grezzo`, `final`, `ingombro`):

- i nomi dei corpi sono nell'attributo `name` di ogni `<object>`;
- unità dichiarata: `millimeter`;
- coordinate assolute nei vertici, `<item>` senza trasformazione;
- lo 0,0,0 del file coincide con l'origine del design (confermato
  dall'utente); Z è l'asse verticale;
- un solo file modello `3D/3dmodel.model`, nessun componente annidato.

Il lettore copre questa struttura più l'attributo `transform` degli `<item>`.
Strutture non previste (oggetti a `<components>`, più file modello) danno un
errore esplicito, non un risultato sbagliato.

## Approcci considerati

Scelta del linguaggio: l'utente ha chiesto C (prima proposta di Claude:
Python con player nel browser, scartata).

In C la questione aperta è la geometria 2D (differenze e offset di sagome):

1. **Clipper2 per i poligoni (scelto dall'utente, su consiglio di Claude).**
   Libreria collaudata per differenze e offset di sagome, esatta (aritmetica
   intera). È C++: sta dietro una piccola interfaccia C (un solo file di
   collegamento), tutto il resto del progetto è C. La verifica resta su
   griglia, quindi il gcode è generato con un metodo e controllato con un
   altro, indipendente.
2. **Griglia e campi di distanza.** Tutto C, ma il nucleo geometrico sarebbe
   codice nuovo da dimostrare, e generazione e verifica condividerebbero gli
   stessi eventuali difetti. Scartato.
3. **Poligoni scritti a mano in C.** Booleane e offset robusti sono il pezzo
   più insidioso della geometria computazionale: troppo rischio dove un
   errore costa un pezzo.

Player: finestra nativa con raylib (C) invece della pagina nel browser.

## Interfaccia

```
gcoder conf.yml            # genera il gcode, stampa riepilogo e avvisi
gcoder conf.yml --view     # genera e apre il player
gcoder inspect file.3mf    # elenca oggetti: nome, ingombro, unità
```

Il riepilogo elenca le lavorazioni riconosciute (tipo, posizione, dimensioni,
profondità), il tempo stimato, l'ingombro dei movimenti rispetto allo zero,
l'esito della verifica e gli avvisi. Codice d'uscita diverso da zero in caso
di errore; in quel caso il gcode non viene scritto.

### conf.yml

```yaml
models:
  file: piastra.3mf        # se presente, i valori sotto sono nomi di corpi
  stock: grezzo            # senza `file`, sono percorsi di file STL
  target: final
  fixtures: [ingombro]     # opzionale; lista o valore singolo; "vite*" ammesso
  units: mm                # solo per STL (mm | cm | m | in); il 3MF le dichiara
  up_axis: z               # z | y

origin:
  offset: [0, 0]           # spostamento XY opzionale rispetto all'origine Fusion
  z_zero: model            # model | stock_top | stock_bottom

tool:
  diameter: 2.0
  flute_length: 8.0        # profondità massima di taglio ammessa

machine:
  spindle_rpm: 10000
  feed_xy: 300             # mm/min
  feed_z: 100
  rapid_rate: 1500         # solo per la stima dei tempi e la simulazione

cut:
  depth_per_pass: 0.5
  through_extra: 0.3       # sfondamento nel martire sui tagli passanti
  stepover: 0.4            # frazione del diametro, per le tasche
  direction: climb         # climb | conventional
  safe_clearance: 5.0      # quota rapidi sopra il punto più alto
  fixture_clearance: 1.0   # margine attorno agli ingombri
  tolerance: 0.05          # tolleranza geometrica (rumore mesh, verifica)
  max_residue: 0.5         # residuo non raggiungibile ammesso; default 0.25 × diametro

output: piastra.nc         # default: nome del conf con estensione .nc
```

Valori di default per tutto tranne `models` e `tool.diameter`. Chiavi
sconosciute o valori non validi: errore. Percorsi relativi al file di config.

**Zero Z.** Default `model`: Z0 è la Z dell'origine Fusion, come per X e Y
(scelta dell'utente, 2026-11-27; prima il default era `stock_top`).
`stock_top` azzera sulla faccia superiore del grezzo; `stock_bottom` sul
martire.

## Come si generano i percorsi

Principi; i dettagli sono nel piano e, dove non fissati, del costruttore.

1. **Caricamento e allineamento.** Grezzo, finito e ingombri sono nello stesso
   sistema di coordinate (stesso design Fusion). Si applicano unità,
   `up_axis` e `origin`: da lì in poi tutto è in coordinate macchina.
2. **Strati.** Le quote Z dei vertici di grezzo e finito dividono lo spessore
   in intervalli a sezione costante. Facce né verticali né orizzontali
   (smusso, raccordo, parete inclinata): il modello non è 2.5D, errore.
3. **Sagome.** Per ogni strato le sezioni di grezzo e finito diventano
   poligoni (contorni esterni e fori), con i vertici della mesh.
4. **Materiale da togliere.** Dov'è grezzo e non finito. Le schegge sotto
   `tolerance` (le due mesh triangolano le stesse curve in modo diverso) si
   scartano. Finito che sporge dal grezzo: errore.
5. **Accessibilità.** La fresa arriva solo dall'alto: ogni sezione deve essere
   contenuta in quella dello strato sotto, per grezzo e finito. Sottosquadri:
   errore.
6. **Centro fresa.** Può stare solo dove dista almeno un raggio dal pezzo
   finito (a quello strato e in quelli sopra). I percorsi di contorno sono la
   curva a distanza esattamente un raggio: per costruzione non intaccano.
7. **Lavorazioni riconosciute:**
   - *Foro tondo* (riconosciuto dal profilo circolare nel modello finito, con
     centro e diametro dai vertici della mesh): diametro = fresa → foratura a
     tuffo con scarico; maggiore → interpolazione elicoidale con G2/G3;
     minore → errore.
   - *Apertura passante* (asola, finestra): contornatura interna; il resto
     cade.
   - *Tasca cieca*: svuotamento completo a passate concentriche.
   - *Contorno esterno / rifilo*: contornatura lungo il profilo del finito,
     solo dove c'è materiale da togliere.
8. **Profondità.** Passate di `depth_per_pass`; i tagli passanti scendono di
   `through_extra` sotto il fondo. Profondità oltre `flute_length`: errore.
9. **Ordine.** Fori, poi tasche, poi aperture interne, per ultimo il contorno
   esterno (i tagli dopo fori e tasche: scelta dell'utente, 2026-11-27);
   dentro ogni gruppo il più vicino. Ogni lavorazione si completa
   prima della successiva.
10. **Ingombri.** Rapidi sempre a quota di sicurezza sopra il punto più alto
    tra grezzo e ingombri. Un taglio che entra nell'impronta di un ingombro
    (allargata di raggio fresa + `fixture_clearance`): errore che indica
    lavorazione e ingombro. Nessuna deviazione automatica.

## Precisione (requisito dell'utente)

La CNC dell'utente dichiara 0,01 mm: l'errore introdotto dal tool deve stare
sotto.

- **Requisito:** ogni punto dei percorsi di finitura (contorni, fori, passata
  finale delle tasche) dista dalla posizione ideale — un raggio fresa dal
  profilo della mesh — al più **0,005 mm**. È verificato dai test. Con
  Clipper2 i tratti dritti sono esatti; gli archi di raccordo attorno agli
  spigoli sono approssimati entro 0,002 mm.
- Fori tondi: centro e diametro dal cerchio interpolato sui vertici della
  mesh, archi G2/G3 esatti.
- Le passate interne di svuotamento delle tasche non sono di finitura e non
  hanno questo vincolo.
- **Fuori dal controllo del tool:** la mesh stessa. Un profilo curvo esportato
  da Fusion è una spezzata; con una rifinitura bassa lo scarto dalla curva
  vera supera 0,01 mm. Va esportato con rifinitura alta (da documentare nel
  README con i valori provati).
- `tolerance` (0,05) non è la precisione dei percorsi: è la soglia sotto cui
  una differenza tra grezzo e finito è considerata rumore. Conseguenza: non
  si può chiedere di asportare uno strato più sottile di `tolerance`.

## Gcode

Dialetto GRBL: `G21 G90 G17 G94`, `G0/G1/G2/G3`, `M3 S…`, `M5`, `M2`. Nessun
ciclo fisso, nessun cambio utensile. Intestazione a commenti con riepilogo
del config e descrizione di dove va portato lo zero. Fine programma: risalita
a quota di sicurezza, mandrino fermo.

## Verifica

Dopo la generazione il tool rilegge il gcode prodotto, lo simula sul grezzo
(mappa di altezze) e confronta il risultato col finito:

- **Intaccatura** (sotto il finito oltre `tolerance`): errore.
- **Materiale rimasto** attaccato al finito: fino a `max_residue` di distanza
  dalla zona a posto → avviso con posizione (es. spigoli interni vivi: una
  fresa tonda lascia circa 0,21 × diametro in uno spigolo a 90°); oltre →
  errore.
- **Pezzi staccati** dal finito (tassello di una finestra, sfrido di un
  rifilo): contano come asportati; avviso con posizione e dimensioni, perché
  il pezzo sarà libero accanto alla fresa.
- **Rapido dentro il materiale**: errore.

Questa verifica è anche l'oracolo dei test end-to-end.

**Errori e `--view` (scelta di Claude).** Se l'errore arriva quando i percorsi
esistono già (intaccatura, urto con un ingombro, residuo eccessivo) e c'è
`--view`, il player si apre lo stesso in modalità "lavorazione rifiutata":
avviso ben visibile e punto del problema evidenziato. Il file gcode non viene
scritto comunque. Errori precedenti (config, modello non 2.5D, sottosquadro,
foro troppo piccolo) restano solo testuali.

## Player (`--view`)

Finestra nativa (raylib). Simula **il gcode effettivamente generato**.

- Scena: grezzo che viene asportato, finito in trasparenza, ingombri in rosso,
  fresa, traccia del percorso (rapidi e tagli distinti), marcatore dello zero
  con assi.
- Asportazione: mappa di altezze; al passaggio della fresa le celle si
  abbassano, quelle passanti spariscono. Per tornare indietro sulla barra si
  riparte da istantanee periodiche.
- Controlli: play/pausa (anche barra spaziatrice), barra di avanzamento
  trascinabile in entrambi i sensi, velocità (da molto lenta a molto veloce),
  rotazione/zoom/spostamento della vista, interruttori per finito, ingombri,
  traccia.
- La barra è sul tempo stimato di lavorazione. Lettura di riga gcode
  corrente, X/Y/Z, tempo.
- Confronto: interruttore che colora il risultato — a posto, materiale
  rimasto, materiale intaccato.
- Lavorazione rifiutata: fascia di avviso con i messaggi, marcatori sui punti.

L'aspetto grafico di dettaglio è del costruttore.

## Vincoli tecnici

- C11, clang, CMake; macOS come piattaforma di riferimento. Un eseguibile
  `gcoder`.
- Librerie esterne, scaricate e fissate a una versione da CMake
  (`FetchContent`): Clipper2 (poligoni, C++), raylib (finestra), libyaml
  (config), miniz (zip del 3MF). L'unico file C++ del progetto è il
  collegamento a Clipper2. Tutto il resto è C, compreso il piccolo lettore
  XML per il 3MF.
- Test: eseguibili C lanciati con `ctest`, su modelli sintetici costruiti nel
  codice più il 3MF reale di Fusion.
- Dimensioni attese: piastre fino a circa 150 × 100 mm.

## Lasciato al costruttore

Ingressi nel materiale (rampa/tuffo), gestione della memoria, grafica e
disposizione del player, testo dei messaggi, organizzazione interna dei
moduli oltre le interfacce fissate nel piano.
