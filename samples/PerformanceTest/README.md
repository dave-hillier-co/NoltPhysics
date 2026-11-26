# Scheduler and memory measurements

Build profiles isolate intermediate files and binaries. `Ported` is the default and
can run all three schedulers; `Managed` removes native job lifetime bookkeeping and
can run `managed` (dedicated workers) or `dotnet` (bounded shared pool). Select the
profile consistently on every build command:

```sh
dotnet build samples/PerformanceTest/PerformanceTest.csproj -c Release -p:NoltJobBackend=Ported
dotnet build samples/PerformanceTest/PerformanceTest.csproj -c Release -p:NoltJobBackend=Managed
dotnet samples/PerformanceTest/bin/Ported/Release/net10.0/PerformanceTest.dll -s=Pyramid -q=Discrete -backend=ported -t=4 -warmup=100 -i=1000 -repeat=5 -no_sleep -json=ported.jsonl
dotnet samples/PerformanceTest/bin/Managed/Release/net10.0/PerformanceTest.dll -s=Pyramid -q=Discrete -backend=managed -t=4 -warmup=100 -i=1000 -repeat=5 -no_sleep -json=managed.jsonl
dotnet samples/PerformanceTest/bin/Managed/Release/net10.0/PerformanceTest.dll -s=Pyramid -q=Discrete -backend=dotnet -t=4 -warmup=100 -i=1000 -repeat=5 -no_sleep -json=dotnet.jsonl
```

`-t` is total physics concurrency **including the calling thread**. `-t=1` tests
caller-only progress. Omit `-t` to sweep from one to the processor count, or use
`-t=max`. Run comparisons sequentially to avoid benchmark interference.

The Python standard-library runner builds both profiles and runs all five supported
profile/backend combinations sequentially at the requested concurrency levels. It
uses the first ported result as a hash baseline and rejects changes across repeats,
backends and concurrency. It saves exact command arguments, process logs, raw JSONL
and a summary of median throughput, allocation and p99 values:

```sh
python3 samples/PerformanceTest/compare-backends.py --output /tmp/nolt-comparison --scene HighSpeed --threads 1 4 --warmup 30 --iterations 200 --repeat 3
```

The output directory must not exist. Use `--skip-build` only with matching existing
binaries, and increase `--timeout` for larger scenes. The runner disables sleeping.

`-warmup=N` advances the world by N extra steps before measuring `-i` steps. It
defaults to zero, preserving existing state hashes. Compare hashes only with the
same scene, total warmup and measured steps, quality, sleeping policy, and precision.
`-validate_hash=0x...` fails the process if a result differs. Warmup frames are not
written to state recordings; use identical warmup settings with `-rs` and `-vs`.

`-repeat=N` recreates and disposes the world and scheduler for each sample. Scene
assets and the temporary allocator remain shared across samples. `-f` produces
per-frame CSV files whose names include backend, quality, concurrency and repetition.

Each line of `-json=path` is a complete independent JSON object. The file is
overwritten for each invocation and flushed after each result. Results include:

- Final simulation hash, backend/profile, scene, repetition, concurrency and timestep.
- Steps/second and median, p95, p99 and maximum frame duration (linear interpolation).
- Process-wide allocated bytes/rate, collection counts by generation, GC pause time,
  managed heap before/after, retained heap, process working set and private memory.
- Runtime, OS, architecture, logical processor count, GC mode, precision/assertion
  configuration, dynamic code support, process thread count and pool thread count.
- Distinct threads that acquired audited collision scratch storage before and after
  the measured loop, new scratch threads during the loop and bounded-retention mode.

Frame duration measures scene update plus physics update. Allocation/GC/CPU/wall
measurements cover the complete measured loop, including any enabled recording or
profiling. Allocation counts include all process threads and competing work. Avoid
`-f`, `-r`, `-p`, `-rs` and `-vs` for throughput comparisons. Process memory is an
observation of the whole process, not an attribution to the scheduler; private
memory includes managed and native storage.

Use `-competing_work=N` to maintain N streams of short CPU work items on the shared
.NET pool during warmup and measurement. Each callback resubmits itself without
parking a pool worker on a semaphore. This deliberately changes the load and should
be held constant across comparisons. Competition is stopped and drained after the
measured loop.

For retention investigations add `-idle_ms=1000 -collect_after_run`. After world and
scheduler disposal, the sample idles and optionally performs full collections before
sampling memory. Collections never occur inside the timed loop. These values include
loaded scene assets, the shared temporary allocator, runtime caches, and any locals
whose lifetime the runtime extends; use a memory profiler to attribute retained roots.
Normal throughput runs should omit `-collect_after_run`.

Use a scene that does not need external assets, such as `Pyramid` or `HighSpeed`, for
quick validation. Asset-backed scenes can locate upstream Jolt assets through
`JOLT_ASSETS`. `-h` lists the remaining options.
