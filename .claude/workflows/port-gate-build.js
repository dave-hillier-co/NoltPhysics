export const meta = {
  name: 'port-gate-build',
  description: 'Build loop of the port gate for one level: build, dispatch one fixer per unit brief, repeat until clean',
  whenToUse: 'After gate.py promote and preflight for a level: pass {root, level, maxRounds}',
  phases: [
    { title: 'Build', detail: 'run gate.py build and read the dispatch table', model: 'haiku' },
    { title: 'Fix', detail: 'one fixer per unit, model from the table' },
  ],
}
const { root, level, maxRounds = 6 } = args
const cmd = `cd ${root} && python3 .claude/skills/port-gate/scripts/gate.py build ${level}`
const history = []
let last = ''
let coordinator = []
for (let round = 1; round <= maxRounds; round++) {
  const r = await agent(
    `Run exactly this shell command once and return its complete standard output, unmodified, in the "stdout" field. Do not interpret it, do not fix anything, do not run anything else.\n\n${cmd}`,
    { label: `build round ${round}`, phase: 'Build', model: 'haiku', effort: 'low',
      schema: { type: 'object', properties: { stdout: { type: 'string' } }, required: ['stdout'] } })
  last = (r && r.stdout) || ''
  const lines = last.split('\n')
  const head = lines.find(l => /^round \d+:/.test(l)) || '(no round line)'
  const rows = lines.map(l => l.split('\t')).filter(f => f.length >= 5 && /\.md$/.test(f[4].trim()))
  coordinator = lines.filter(l => /\tcoordinator\t/.test(l) || /unrouted|outside units|no parsed diagnostics/.test(l))
  history.push({ round, head, fixers: rows.length, coordinator: coordinator.length })
  log(`${head} -> ${rows.length} fix briefs, ${coordinator.length} coordinator items`)
  if (/^build clean$/m.test(last)) return { clean: true, history, coordinator, last }
  const errors = Number((head.match(/(\d+) errors/) || [])[1] || 0)
  const prev = history.slice(-3, -1).map(h => h.errors)
  history[history.length - 1].errors = errors
  if (prev.length === 2 && prev.every(e => e === errors) && errors > 0)
    return { clean: false, stopped: 'error count has not changed for two rounds: a convention, graph or hand-unit problem, not a fixer problem', history, coordinator: coordinator.slice(0, 40), last }
  if (!rows.length) return { clean: false, stopped: 'nothing dispatchable', history, coordinator, last }
  await parallel(rows.map(f => () => agent(
    `Read the brief at \`${f[4].trim()}\` completely and carry it out exactly.`,
    { label: `r${round} ${f[2]}`, phase: 'Fix', model: f[1].trim() })))
}
return { clean: false, stopped: 'round limit', history, coordinator, last }
