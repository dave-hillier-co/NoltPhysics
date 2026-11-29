#!/usr/bin/env python3
"""Whole-run time profiles of a port against its source, compared by subsystem.

Subcommands:
  record <binary> <prefix> <runs> [args...]
      Run <binary> [args...] <runs> times, each under macOS `sample` for the whole run, writing
      <prefix>-<n>.txt and the program's output to <prefix>-<n>.out. Profile the source build the same
      way, with the same arguments, and name the files so that both share a stem:
      <stem>-port-<n>.txt and <stem>-cpp-<n>.txt.
  compare <stem> <port rate> <source rate>
      Self time per step (from each build's steps/s) summed by subsystem, port against source, then the
      port's top functions with their source counterpart.

Compare subsystems, not functions: a function the source inlines has no frame of its own there, so
it shows as port-only. Edit CATEGORIES for another codebase; the first matching pattern wins.
"""
import collections
import glob
import re
import subprocess
import sys

CATEGORIES = [
    ('solver', r'ContactConstraintManager::(sSolve|Solve|WarmStart|sWarmStart|StoreApplied|sStoreApplied)|ConstraintPart|GetInverseInertia|CalculateSolverSteps|IslandBuilder|LargeIsland|Integrate|MotionProperties|SolveVelocity|SolvePosition|SetupVelocityConstraint|WarmStartVelocityConstraint|GetRotationInConstraintSpace'),
    ('contact cache', r'ContactConstraintManager::(TemplatedGetContactsFromCache|GetContactsFromCache|TemplatedAddContactConstraint|AddContactConstraint|CreateConstraint|Prepare|Finalize|SortContacts)|LockFreeHashMap|LFHM|Cached|ContactAllocator|QuickSort|InsertionSort'),
    ('broadphase', r'QuadTree|BroadPhase|sPartition|FindCollidingPairs|LoadChild|GetChildBounds|FixedSizeFreeList'),
    ('compound', r'CompoundShape'),
    ('mesh walk', r'MeshShape|HeightFieldShape|AABBTree|NodeCodec|TriangleCodec|WalkTree|DecodingContext|HalfFloat'),
    ('GJK/EPA', r'GJK|EPA|ConvexHullBuilder|Penetration|Minkowski|Support|TransformedConvexObject|AddConvexRadius|ClosestPoint|CollideConvexVsTriangles|Plane::'),
    ('narrowphase other', r'ManifoldBetweenTwoFaces|ClipPoly|Prune|GetSupportingFace|ContactManifold|Reduction|Collector|CollideShape|sCollideConvexVsConvex|OrientedBox|AABox|CollisionDispatch|Shape::'),
    ('physics step', r'PhysicsSystem|Body::|BodyManager|Job|Barrier|Semaphore|tlv'),
    ('runtime', r'CoreLib|Rhp|memmove|memset|Memmove|SpanHelpers|ThrowHelper|chkstk|platform'),
]


def norm(name):
    """One name for a function in both builds: no parameters, template arguments, namespaces or hash suffixes."""
    s, prev = name, None
    while prev != s:  # template arguments first: C++ names carry casts such as <(JPH::EMotionType)2>
        prev = s
        s = re.sub(r'<[^<>]*>', '', s)
    s = re.sub(r'\(.*$', '', s)
    s = s.replace('JPH::', '').replace('Nolt_Nolt_', '').replace('S_P_CoreLib_', 'CoreLib_')
    s = re.sub(r'_[0-9a-f]{8,}$', '', s)
    if '::' not in s:
        s = s.replace('__', '::').replace('_', '::')
    return s


def load(pattern):
    """Share of self-time samples per function over every file matching pattern ("Sort by top of stack")."""
    counts = collections.Counter()
    for path in glob.glob(pattern):
        on = False
        for line in open(path):
            if 'Sort by top of stack' in line:
                on = True
                continue
            if 'Binary Images' in line:
                on = False
            if not on:
                continue
            m = re.match(r'\s+(.+?)\s+\(in (.+?)\)\s+(\d+)\s*$', line)
            if not m or m.group(2) in ('libsystem_kernel.dylib', 'dyld') or 'dyld' in m.group(1):
                continue
            counts[norm(m.group(1))] += int(m.group(3))
    total = sum(counts.values())
    if not total:
        sys.exit(f'no samples in {pattern}')
    return {k: v / total for k, v in counts.items()}


def category(name):
    for c, rx in CATEGORIES:
        if re.search(rx, name):
            return c
    return 'other'


def compare(stem, port_rate, source_rate):
    port, source = load(f'{stem}-port-*.txt'), load(f'{stem}-cpp-*.txt')
    ps, ss = 1000 / port_rate, 1000 / source_rate
    agg = collections.defaultdict(lambda: [0.0, 0.0])
    for k, v in port.items():
        agg[category(k)][0] += v * ps
    for k, v in source.items():
        agg[category(k)][1] += v * ss
    print(f"{'subsystem':18}{'port':>7}{'source':>8}{'gap':>7}  (ms/step; port {ps:.2f}, source {ss:.2f}, gap {ps - ss:.2f})")
    for c, (p, q) in sorted(agg.items(), key=lambda kv: -(kv[1][0] - kv[1][1])):
        print(f'{c:18}{p:7.3f}{q:8.3f}{p - q:7.3f}')
    print('\ntop port functions (ms/step), source counterpart where the names match:')
    for k, v in sorted(port.items(), key=lambda kv: -kv[1])[:22]:
        print(f'  {v * ps:6.3f}  source {source.get(k, 0) * ss:6.3f}  {k[:95]}')


def record(binary, prefix, runs, args):
    for n in range(1, runs + 1):
        with open(f'{prefix}-{n}.out', 'w') as out:
            proc = subprocess.Popen([binary, *args], stdout=out, stderr=subprocess.STDOUT)
            subprocess.run(['sample', str(proc.pid), '600', '1', '-mayDie', '-file', f'{prefix}-{n}.txt'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            proc.wait()
        print(f'{prefix}-{n}.txt')


def main():
    if len(sys.argv) >= 5 and sys.argv[1] == 'record':
        record(sys.argv[2], sys.argv[3], int(sys.argv[4]), sys.argv[5:])
    elif len(sys.argv) == 5 and sys.argv[1] == 'compare':
        compare(sys.argv[2], float(sys.argv[3]), float(sys.argv[4]))
    else:
        sys.exit(__doc__)


if __name__ == '__main__':
    main()
