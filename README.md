# xhci

USB 3.x xHCI 1.2 host controller IP (`RegIf` APB4 slave + optional `RegManager` TRB DMA).

## Features

- Capability & operational registers (`CAPLENGTH/HCIVERSION`, `HCSPARAMS1`, `USBCMD` `R/S`/`HCRST`/`INTE`, `USBSTS`, `CRCR`).
- Root hub port state machines (`PORTSC[0..ports-1]` with `CCS`, Port Reset `PR` -> `PED=1, PRC=1` + `PCD` IRQ).
- Command ring processor (`No-Op` `9`, `Enable Slot` `11`, `Address Device` `12`) via PIO or `RegManager#(32,32)` TRB DMA (`dma: true`).
