# Elaborazione ToF a tre zone (STM32H7)

`build_tof_model.m` costruisce il modello, `run_tof_codegen.m` genera il codice in
`firmware/stm32_h7/EmbeddedCoder/rover_tof_zones/`, `run_tof_simulations.m` esegue le sequenze di prova.

## MISRA C:2012

Controllo con `cppcheck` e il suo addon MISRA (copre una parte delle regole), dalla cartella del codice generato:

```
cppcheck --addon=misra --enable=style --suppress=missingIncludeSystem --std=c99 -I. rover_tof_zones.c
```

Il modello usa `CastingMode = Standards`, parentesi complete e indici dei cicli senza segno.
Restano 12 segnalazioni, in deroga:

| Regola | Quante | Motivo |
|---|---|---|
| 2.5 | 8 | macro definite dal generatore e non usate (stessa deroga dei Makefile del progetto) |
| 8.7 | 3 | interfaccia del modello, chiamata da altri file (stessa deroga dei Makefile) |
| 2.7 | 1 | parametro non usato in `rover_tof_zones_initialize`: firma fissata dall'interfaccia rientrante |
