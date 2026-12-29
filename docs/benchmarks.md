# Protocol

[Distant background experiment](background.md) compares fixed budgets across 450 withheld images.

[Sequential five-minute trainer comparison and masking tests](motion.md) include a repeat without competing project jobs.

[Five-minute global mapping and accelerated gradients](five-minute.md) covers the 0.6.1 experiments.

[One-minute comparison](minute.md) at 9,000 steps and 200,000 splats

| Engine | Median staged seconds | PSNR | SSIM |
|---|---:|---:|---:|
| Native CUDA | 46.106 | 19.398 | 0.60905 |
| Spirula Vulkan | 84.143 | 20.250 | 0.61967 |
| Aertak | Adapter incompatible | — | — |

See [minute-long street reconstruction](minute.md) for the milestone 6 RTX 4090 protocol and results. The shorter benchmarks below are earlier development baselines.

Measure inspection, sequential decoding, projection and writes separately with a monotonic clock. Keep input hashing separate. Run at least three repetitions and retain median and range. Report exact clip length, hardware, driver, preset, dimensions, actual decoded and output counts, byte traffic and peak memory where measured. Never treat CUDA SM busy time as NVDEC utilization. Mark cold cache only after demonstrated eviction.

| Native to trained scene | Input | Time | Quality |
|---|---|---|---|
| Spirula Vulkan 2026.12.15 | 8 s staged rig | [timings](native.md) | [evaluation](native.md) |
| Aertak 0.5.40 | size unsupported in reviewed adapter | unavailable | unavailable |
| Splatter360 | 8 s MAX2 | 49.54 s end to end | 21.95 dB masked PSNR |

Future comparisons require the same translated 10–15 s, 60 s and 5 min sections, identical timestamp holdouts, aligned poses, matched resolution, reported conversions and independent visual checks. Compare PSNR/SSIM, seams, floaters, scene coverage, time to matched quality and peak resources. Record cold and warm measurements separately. Flag regressions above ten percent.

## Measured development run

Windows x64, Threadripper 1950X, 32 hardware threads, RTX 4090, driver 621.01. Three separate processes per path, unspecified filesystem cache state. Six 512×512 views plus 1024×512 panorama at 2 Hz. Preview time includes decoder setup, demux, decode, projection, device download where applicable and file writing. Process startup, inspection, input hashing and final JSON are outside this interval.

| Input and path | Preview median ms | Min–max ms | Projection including transfers median ms |
|---|---:|---:|---:|
| GS010020 CPU | 1580 | 1570–1605 | 303 |
| GS010020 CUDA | 905 | 881–921 | 28 |
| GS020019 first 10 s CPU | 4612 | 4604–4668 | 809 |
| GS020019 first 10 s CUDA | 2223 | 2220–2296 | 75 |

Short run paired 100/100 with zero skew, producing seven timestamps. Across 49 images and 14,680,064 pixels, the maximum channel difference was 1/255. The outdoor test decoded 301 pairs including interval-end lookahead, selected 20, dropped none and downloaded 140 RGB buffers totaling 120 MiB on CUDA. Median CUDA kernel time was 15.26 ms within the 75 ms projection stage. Median time inside decoder calls was 1908 ms, making decoding the next optimization target. These are host API durations and can include waiting. These early projection tests did not include training or device memory traces. Raw records are in benchmarks/parity.json and benchmarks/outdoor.json.
