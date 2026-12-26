# RX-7 FD EV additions to stm32-vcu

This branch (`rx7`) is the RX-7 FD3S EV conversion's fork of Damien Maguire's
[Stm32-vcu](https://github.com/damienmaguire/Stm32-vcu). It is used as the `vcu/` submodule of
`rx7-vehicle-sw`.

## Rules

- All RX-7 code lives in new files in this folder (`src/rx7/`) and `include/rx7/`.
- Changes to upstream files are kept to small hooks, each marked with a `// RX7:` comment, so
  upstream updates merge cleanly. `git grep "RX7:"` lists every one.
- Never commit to `master`. `master` mirrors upstream; `rx7` is our working branch.
- Upstream updates are taken deliberately (see `docs/vcu-fork.md` in rx7-vehicle-sw), then the
  simulator tests and the bench are re-run before anything is flashed to the car.

## Contactor weld watchdog (`rx7_weld.cpp`, `weld_core.c`)

> **Safety-critical: contactor coordination.** Software can't open a welded contactor. This only
> notices one and stops the VCU from closing anything else. Isolate the pack with the MSD.

Every 10 ms it compares the three coil outputs (`dcsw_out` main positive, `prec_out` precharge,
`NegContactor` if assigned) with the bus voltage `udc`.

| `WeldStat` | Meaning | Precharge / drive / charge / preheat allowed? |
|---|---|---|
| 0 Off | `WeldChk` = 0 | yes |
| 1 Closed | a coil is commanded on: nothing to check | yes (as stock) |
| 2 Bleeding | all coils off, bus still >= 60 V, inside the 10 s bleed window | **no**, waits |
| 3 Ok | all coils off, bus < 60 V | yes |
| 4 NoSense | no fresh bus voltage (not ISA/IVT shunt, or 0x522 silent > 0.5 s) | `WeldChk` 1: yes. 2 (Strict): **no** |
| 5 Welded | all coils off 10 s and bus >= 60 V for 0.5 s | **no, latched until power cycle** |

On Welded it posts `CONTWELD` (a STOP error, shown in `lasterr`), sets the `WarnIndication`
output if one is assigned, and holds `opmode` at Off. Turning `WeldChk` off does not clear a
latched fault. The 60 V, 10 s and 0.5 s values are fixed in `include/rx7/weld_core.h` on purpose.

What it can and can't see depends on where `udc` is measured. With the ZombieVerter's ISA
convention (`udc` = U1 on the load side of the main positive, referenced to pack negative on the
pack side of the negative contactor):
- Main positive or precharge welded: seen (the load side reads pack voltage).
- Both welded: seen.
- **Negative alone welded: not seen.** That needs a second measurement (pack positive to load-side
  negative) or auxiliary contacts.

Only ISA shunt types (`ShuntType` 1 or 4) keep `udc` live while Off. The IVT 3 Pro's 29-bit
frames aren't received yet (planned item 1), so on the car today it reads NoSense and never trips.
Measure the real bleed time on the bench before relying on 10 s.

Host tests: `make -C test/rx7`.

## Planned work

1. CAN driver: receive 29-bit identifiers below 0x800 and pass the extended flag to callbacks.
   libopeninv drops it today, and every IVT 3.0 Pro message (0x100-0x105) is one of these.
2. Bring in the contactor + isolation core from `rx7-vehicle-sw/hil/contactor-iso/firmware/lib/core`
   once the bench has proven it, replacing the stock precharge/contactor logic in `Ms10Task`.
3. IVT 3.0 Pro shunt type (E2E-checked), keypad protocol, RX-7 vehicle class.

## License

GPL-3.0, like upstream. Anything compiled into this firmware is covered if it is ever distributed.
