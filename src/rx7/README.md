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

## Contactor watchdog (`rx7_contmon.cpp`, `contmon_core.c`)

> **Safety-critical: contactor coordination.** A software monitor only, behind the hardware chain.
> It can't open a welded contactor; it notices one and stops the VCU from closing anything else.
> Isolate the pack with the MSD.

Every 10 ms it compares the coil outputs (`dcsw_out` main positive, `prec_out` precharge,
`NegContactor` if assigned) with the bus voltage `udc` and current `idc` from the ISA/IVT shunt.

| Fault | Trigger | Action |
|---|---|---|
| `CONTWELD` | every coil off for 10 s, bus still >= 60 V for 0.5 s | hold Off |
| `BUSLOST` | main (and negative) closed for 0.5 s, then bus < 60 V **and** \|idc\| < 5 A for 0.2 s | open every contactor now, hold Off |

Both are STOP errors (shown in `lasterr`), latch until power cycle, set `ContStat`, and drive the
`WarnIndication` output if one is assigned. Holding Off blocks precharge, drive, charge and
preheat. Turning `ContChk` off does not clear a latched fault. All thresholds are fixed in
`include/rx7/contmon_core.h` on purpose.

`BUSLOST` needs zero current as well as a dead bus because an open fuse can't carry current. If
current is flowing, the bus is alive and a low `udc` is a sense fault; tripping on it would open
the contactors under load and drop drive on the road. It can't tell a blown pyro/MSD/thermal fuse
from a contactor that dropped out (coil supply lost): both get the same response.

| `ContStat` | Meaning | Closing allowed? |
|---|---|---|
| 0 Off | `ContChk` = 0 | yes |
| 1 Closed | a coil is commanded on, bus healthy | yes (as stock) |
| 2 Bleeding | all coils off, bus still >= 60 V, inside the 10 s bleed window | **no**, waits |
| 3 Ok | all coils off, bus < 60 V | yes |
| 4 NoSense | no fresh voltage or current (not ISA/IVT, or 0x522/0x521 silent > 0.5 s) | `ContChk` 1: yes. 2 (Strict): **no** |
| 5 Welded | `CONTWELD` latched | **no** |
| 6 BusLost | `BUSLOST` latched | **no** |

What the weld check can see depends on where `udc` is measured. With the ZombieVerter's ISA
convention (`udc` = U1 on the load side of the main positive, referenced to pack negative on the
pack side of the negative contactor):
- Main positive or precharge welded: seen. Both welded: seen.
- **Negative alone welded: not seen.** That needs a second measurement or auxiliary contacts.

Only ISA shunt types (`ShuntType` 1 or 4) keep `udc` live while Off. The IVT 3 Pro's 29-bit
frames aren't received yet (planned item 1), so on the car today it reads NoSense and never trips.
Measure the real bleed time on the bench before relying on 10 s.

Host tests: `make -C test/rx7`.

## Driver fault manager (`rx7_faults.cpp`, `fault_core.c`)

> **Safety-critical: BMS limits, contactor coordination, precharge.** A supervisory layer over the
> stock checks, the Orion BMS 2 and the hardware chain. It never closes a contactor, never restores
> torque and never opens contactors while driving. Its only actions: refuse a new start or charge,
> and end a charge in progress through the stock 3 s shutdown.

Every 100 ms it evaluates 24 faults and publishes `FltRed` (14 bits), `FltAmber` (10 bits),
`FltRedEn`, `FltAmbEn` (values 2400-2403). Each fault has a parameter in the **RX7 Faults** tab:
0 = Off, 1 = Warn (bit only), 2 = Act (bit plus its action). Weld and bus lost follow `ContChk`.
The full table (bits, triggers, actions, defaults, screen text) is in the RX7 fault handling
document and in `project-files/zombieverter/rx7_fault_frame.md`.

A bit sets after its condition holds for its debounce time and clears 2 s after it goes away.
Weld and bus lost stay set until power cycle.

**Clear request** (keypad 1 key 12, 5 s hold): `FltClrReq` (2404) = 1 from the keypad,
`FltClrState` (2405) = 0 Idle, 1 InProgress, 2 Cleared, 3 Refused. Refused at once unless the VCU
is in Off or PchFail. Otherwise it moves PchFail to Off, drops every hold, re-checks for 1 s, and
reports Cleared if no red fault remains. Weld and bus lost can't be cleared this way (power cycle
only, Shawn's decision 2026-12-26). After a clear, no start is accepted until the start input has
been released.

BMS freshness is timed only for `BMS_Mode` 1 (SimpBMS-format 0x373, which the Orion can be set up
to send). Isolation uses `BMS_Isolation`; 0 means no reading.

Host tests: `make -C test/rx7`.

## Planned work

1. CAN driver: receive 29-bit identifiers below 0x800 and pass the extended flag to callbacks.
   libopeninv drops it today, and every IVT 3.0 Pro message (0x100-0x105) is one of these.
2. Bring in the contactor + isolation core from `rx7-vehicle-sw/hil/contactor-iso/firmware/lib/core`
   once the bench has proven it, replacing the stock precharge/contactor logic in `Ms10Task`.
3. IVT 3.0 Pro shunt type (E2E-checked), keypad protocol, RX-7 vehicle class.

## License

GPL-3.0, like upstream. Anything compiled into this firmware is covered if it is ever distributed.
