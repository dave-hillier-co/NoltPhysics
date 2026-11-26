# Deterministic .NET adaptation

The pinned SDK supplies Roslyn; the tool evaluates the actual Nolt project through MSBuild to
obtain references, compile inputs, symbols and language options. It rejects compilation errors,
unknown ownership expressions and a Managed job representation with native lifetime bookkeeping.
No NuGet Roslyn version floats independently of the SDK.

Run from the repository root:

```sh
dotnet run --project port/tools/DotNetAdapt -c Release -- self-test
dotnet run --project port/tools/DotNetAdapt -c Release -- audit --root . --profile Managed --manifest /tmp/managed-inputs.json
dotnet run --project port/tools/DotNetAdapt -c Release -- check --root . --profile Managed --manifest /tmp/managed-inputs.json
dotnet run --project port/tools/DotNetAdapt -c Release -- apply --root . --profile Managed --manifest /tmp/managed-inputs.json --output /tmp/nolt-managed-candidate
```

`audit` explicitly accepts the current reviewed snapshot and writes its manifest. `check` and
`apply` require that exact manifest: missing, extra or modified source/configuration/reference
inputs fail. Use a new destination for each `apply`; the input tree is never edited. A candidate
contains the complete library project, source, build configuration and manifest, and is published
only after semantic validation, a second idempotence pass and a successful `dotnet build`.
Diagnostic staging directories remain available if validation fails.

Use `--asserts false` and `--double true` to select other configurations and accept a separate
manifest for each. Inactive preprocessor branches are preserved, but require their own semantic
run. Run both profiles and both assertion settings; one compilation cannot validate all branches.

DN001 is an actual semantic transformation: it recognizes `ArrayPool<T>.Return` through aliases,
recursively checks struct fields, and inserts or changes only a literal `clearArray` argument.
Unknown expressions fail instead of discarding side effects. Explicit runtime reference checks
are accepted. DN002 validates the handwritten lifetime migration; DN003–DN006 are versioned
backend/source branches, not inferred synchronization rewrites. Their source hashes and the rule
catalog are inputs to the manifest. Lock/barrier redesign remains a separate experiment.

The manifest records the reviewed Git revision and local patch hash, all source/configuration
and adapter hashes, reference assembly hashes, SDK/Roslyn versions, symbols, selected profile and
output hashes. The catalog pins the upstream revision. Paths are relative; no timestamp or host
path enters the manifest. Audit a stable tree: editing another file while accepting/replaying
inputs intentionally invalidates the manifest. Review and commit the snapshot and its manifest
together when promoting a profile. This tool does not regenerate the model-assisted C++ port.

The self-test covers aliases, wrong methods, structs containing references, primitive arrays,
named arguments, generic constraints, unsupported side effects, both active symbol branches and
semantic idempotence. Simulation and scheduler tests remain required: semantic compilation cannot
prove absence of races or deadlocks.
