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

## Planned work

1. CAN driver: receive 29-bit identifiers below 0x800 and pass the extended flag to callbacks.
   libopeninv drops it today, and every IVT 3.0 Pro message (0x100-0x105) is one of these.
2. Bring in the contactor + isolation core from `rx7-vehicle-sw/hil/contactor-iso/firmware/lib/core`
   once the bench has proven it, replacing the stock precharge/contactor logic in `Ms10Task`.
3. IVT 3.0 Pro shunt type (E2E-checked), keypad protocol, RX-7 vehicle class.

## License

GPL-3.0, like upstream. Anything compiled into this firmware is covered if it is ever distributed.
