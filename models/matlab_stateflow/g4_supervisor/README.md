# Supervisore STM32G4 (Diversita Livello 2 - T32)

`build_g4_supervisor.m` costruisce il modello (`g4_supervisor.slx`), `run_g4_supervisor_simulations.m` esegue gli 8 scenari di validazione Simulink e `run_g4_supervisor_codegen.m` genera il codice C in `firmware/stm32_g4/EmbeddedCoder/g4_supervisor/` insieme ai vettori SIL bit-exact (`tests/unit/sil_g4_supervisor/sil_vectors.h`).

## MISRA C:2012

Controllo con `cppcheck` e il suo addon MISRA (copre una parte delle regole), dalla cartella del codice generato:

```
cppcheck --addon=misra --enable=style --suppress=missingIncludeSystem --std=c99 -I. g4_supervisor.c
```

Il modello usa `TargetLangStandard = C99 (ISO)`, `DataTypeReplacement = CDataTypesFixedWidth`, `PurelyIntegerCode = on`, `CastingMode = Standards`, `ParenthesesLevel = Maximum`, rami `else`/`default` espliciti e conteggio bit senza cicli con shift con segno.
Restano 3 segnalazioni MISRA, tutte in deroga (stesso criterio per il modello dimostrativo T02 `g4_safety_demo.c` in `firmware/stm32_g4/EmbeddedCoder/g4_safety_demo/`, anch'esso ridotto da 41 a 3 segnalazioni della sola regola 8.7):

| Regola | Quante | Motivo |
|---|---|---|
| 8.7 | 3 | interfaccia pubblica del modello (`g4_supervisor_M`, `g4_supervisor_step`, `g4_supervisor_initialize`), chiamata da altri file (`g4_rtsa_tasks.c`, `test_g4_supervisor_sil.c`, `test_g4_app_bridge.c`; stessa deroga dei Makefile del progetto) |
