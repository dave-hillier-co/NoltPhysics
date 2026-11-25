#!/bin/sh
# Runs the test project on x64 in an emulated linux/amd64 container, at each instruction-set level
# the port dispatches on, so the SSE and AVX branches are executed on an arm64 machine.
# The tree is copied first: the container never writes into the repository.
# Usage: port/tools/test_x64.sh [scratch directory]
set -e
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
WORK="${1:-${TMPDIR:-/tmp}/nolt-x64}"
rm -rf "$WORK" && mkdir -p "$WORK"
rsync -a --exclude bin --exclude obj "$ROOT/Directory.Build.props" "$ROOT/Port.Symbols.props" "$ROOT/src" "$ROOT/tests" "$WORK/"
docker run --rm --platform linux/amd64 -v "$WORK":/w -w /w mcr.microsoft.com/dotnet/sdk:10.0 sh -c '
  dotnet build tests/Nolt.Tests/Nolt.Tests.csproj -nologo -v:q -clp:NoSummary || exit 1
  run() { echo "--- $1"; shift; env "$@" dotnet test tests/Nolt.Tests/Nolt.Tests.csproj --no-build -nologo 2>&1 | grep -E "^(Passed|Failed)!|\[FAIL\]" ; }
  run "AVX2 and FMA available" X=1
  run "AVX off: SSE4.2"        DOTNET_EnableAVX=0
  run "SSE4.1 off: SSE2"       DOTNET_EnableAVX=0 DOTNET_EnableSSE41=0
  run "intrinsics off: scalar" DOTNET_EnableHWIntrinsic=0
'
