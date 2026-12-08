# axidelay

Configurable bus delay and backpressure stress-injector IP (`RegTarget` upstream -> `RegManager` downstream) controlled over `RegIf` (APB4 wrapper emitted).

## Operating Modes (`ctrl.mode` when `ctrl.en = 1`)

- `0` Bypass: zero injected latency (`stat_stall_cyc` unchanged).
- `1` Fixed: adds exact `req_delay` request cycles and `rsp_delay` response cycles.
- `2` LFSR random: pseudo-random request/response wait cycles bounded by `req_delay` / `rsp_delay` (parameterized `8/16/32`-bit Galois LFSR seeded via `seed`).
- `3` Burst-stall (`burstStall` feature): periodic passing/stalling windows controlled by `burst_cfg.{pass_len,stall_len}`.

## Registers

| Offset | Name | Description |
| :---: | :---: | :--- |
| `0x00` | `ctrl` | `mode[1:0]`, `en[2]`, `clr_stats[3]` (W1P) |
| `0x04` | `req_delay` | Request-phase fixed delay / LFSR upper bound (`[5:0]`) |
| `0x08` | `rsp_delay` | Response-phase fixed delay / LFSR upper bound (`[5:0]`) |
| `0x0C` | `seed` | LFSR seed; writing reloads PRNG (reset `0x0000ACE1`) |
| `0x10` | `burst_cfg` | `stall_len[7:0]`, `pass_len[15:8]` (`burstStall` feature) |
| `0x14` | `stat_txns` | Completed upstream transactions (`stats` feature) |
| `0x18` | `stat_stall_cyc` | Injected stall cycles (`stats` feature) |
| `0xF4` | `arch_id` | Architecture ID (`0x08000001`) |
| `0xF8` | `cap` | `{14'b0, stats, burstStall, lfsrWidth[7:0], maxDelay[7:0]}` |
| `0xFC` | `version` | IP version (`0x00010000`) |
