export const meta = {
  name: 'port-gate-levels',
  description: 'Gate a range of levels in order: promote, build loop, test loop, reviews; stops at the first level that cannot be made clean',
  whenToUse: 'When every unit of the range is staged. Pass {root, from, to}. The coordinator still reads each level log and runs accept and green.',
  phases: [
    { title: 'Run', detail: 'gate.py commands', model: 'haiku' },
    { title: 'Fix build', detail: 'one fixer per unit' },
    { title: 'Fix tests', detail: 'one diagnoser per failure group' },
    { title: 'Review', detail: 'one reviewer per untested unit', model: 'sonnet' },
  ],
}
const { root, from, to, buildRounds = 8, testRounds = 4 } = args
const G = `cd ${root} && python3 .claude/skills/port-gate/scripts/gate.py`
const sh = async (cmd, label) => {
  const r = await agent(
    `Run exactly this shell command once and return its complete standard output, unmodified and untruncated, in the "stdout" field. Do not interpret it, do not fix anything, do not run anything else.\n\n${cmd} 2>&1`,
    { label, phase: 'Run', model: 'haiku', effort: 'low',
      schema: { type: 'object', properties: { stdout: { type: 'string' } }, required: ['stdout'] } })
  return (r && r.stdout) || ''
}
const table = out => out.split('\n').map(l => l.split('\t')).filter(f => f.length >= 5 && /\.md\s*$/.test(f[f.length - 1]))
const dispatch = (rows, phase, tag) => parallel(rows.map(f => () =>
  agent(`Read the brief at \`${f[f.length - 1].trim()}\` completely and carry it out exactly.`,
    { label: `${tag} ${f[2]}`, phase, model: f[1].trim() })))

async function buildLoop(n) {
  const counts = []
  for (let round = 1; round <= buildRounds; round++) {
    const out = await sh(`${G} build ${n}`, `L${n} build ${round}`)
    const head = out.split('\n').find(l => /^round \d+:/.test(l)) || '(no round line)'
    const errors = Number((head.match(/(\d+) errors/) || [])[1] || 0)
    const rows = table(out).filter(f => f[1].trim() !== 'coordinator')
    const coordinator = out.split('\n').filter(l => /\tcoordinator\t/.test(l)).map(l => l.slice(0, 400))
    log(`L${n} ${head} -> ${rows.length} fix briefs`)
    if (/^build clean$/m.test(out)) return { clean: true, rounds: round, coordinator }
    if (!rows.length) return { clean: false, why: 'nothing dispatchable', head, coordinator, tail: out.slice(-1500) }
    const prev = counts.slice(-2)
    counts.push(errors)
    if (prev.length === 2 && prev.every(e => e === errors) && errors > 0)
      return { clean: false, why: 'error count unchanged for two rounds', head, coordinator, tail: out.slice(-1500) }
    await dispatch(rows, 'Fix build', `L${n} b${round}`)
  }
  return { clean: false, why: 'build round limit' }
}

const levels = []
for (let n = from; n <= to; n++) {
  let pre = await sh(`${G} promote ${n}; ${G} preflight ${n}`, `L${n} promote`)
  // The runner is a small model copying command output: check once more before believing a failure.
  if (!/all targets present/.test(pre)) pre = await sh(`${G} preflight ${n}`, `L${n} preflight again`)
  if (!/all targets present/.test(pre)) { levels.push({ level: n, stopped: 'targets missing', detail: pre.slice(-1500) }); break }
  let build = await buildLoop(n)
  if (!build.clean) { levels.push({ level: n, stopped: 'build', build }); break }
  let tests = null
  for (let round = 1; round <= testRounds; round++) {
    const out = await sh(`${G} test ${n}`, `L${n} test ${round}`)
    const head = out.split('\n').find(l => /^round \d+: test/.test(l)) || '(no test line)'
    log(`L${n} ${head}`)
    if (/^tests clean$/m.test(out)) { tests = { clean: true, head }; break }
    const rows = table(out).filter(f => f[1].trim() !== 'coordinator')
    tests = { clean: false, head, tail: out.slice(-2000) }
    if (!rows.length) break
    await dispatch(rows, 'Fix tests', `L${n} t${round}`)
    build = await buildLoop(n)
    if (!build.clean) break
  }
  if (!build.clean) { levels.push({ level: n, stopped: 'build after test fixes', build }); break }
  if (!tests || !tests.clean) { levels.push({ level: n, stopped: 'tests', tests }); break }
  const rev = table(await sh(`${G} review ${n}`, `L${n} review briefs`)).filter(f => f[0].trim() === 'review')
  if (rev.length) await dispatch(rev, 'Review', `L${n} review`)
  build = await buildLoop(n)   // delivers review findings to the units' fixers
  if (!build.clean) { levels.push({ level: n, stopped: 'build after review findings', build }); break }
  const retest = await sh(`${G} test ${n}`, `L${n} retest`)
  const clean = /^tests clean$/m.test(retest)
  levels.push({ level: n, built: true, tests: (retest.split('\n').find(l => /^round \d+: test/.test(l)) || '').slice(0, 200), reviews: rev.length, coordinator: build.coordinator })
  if (!clean) { levels[levels.length - 1].stopped = 'tests after review fixes'; levels[levels.length - 1].tail = retest.slice(-2000); break }
}
return { levels }
