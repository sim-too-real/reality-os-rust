# Batch check

**Classification:** `OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT`

Recordings: 2. Exit code: `0`.

Child wall time total 891 ms, median 445 ms, maximum 469 ms. Parent elapsed 972 ms. Total file bytes: 301689778.

peak_working_set_bytes and peak_private_bytes are samples of the child process during the check. They are not an allocator peak. max_read_chunk_uncompressed_bytes is the largest decompressed chunk selected for reading, not the retained observation memory. These times are this run. They are not a guaranteed episodes-per-minute rate.

| File bytes | Exit | Class | Decoded | Wall ms | Working set | Suitability |
|---|---|---|---|---|---|---|
| `artifacts\external\dualarx\livingroom_T-shirt_folding_DualArxR5a_251107_100905_0.mcap` 152310520 | 0 | completed_no_requirement_violation | 24892 | 469 | 29827072 | - |
| `artifacts\external\dualarx\livingroom_T-shirt_folding_DualArxR5a_251107_180722_0.mcap` 149379258 | 0 | completed_no_requirement_violation | 25133 | 422 | 31240192 | - |

Reproduction: `realityos-shadow batch artifacts\external\dualarx --config examples\shadow-hold\external\folding_dual_arx_r5a.config.json`
