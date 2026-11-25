export const meta = {
  name: 'port-wave',
  description: 'Translate every unit of a wave manifest into staging, one agent per unit, with one retry on the capable tier',
  whenToUse: 'After brief.py wave: pass {base, rows} where rows are [unit, "h"|"s", level] from the manifest',
  phases: [
    { title: 'Translate', detail: 'one translator per unit, model from the manifest' },
    { title: 'Retry', detail: 'blocked or failed units once more on sonnet', model: 'sonnet' },
  ],
}
const MODELS = { h: 'haiku', s: 'sonnet' }
const prompt = unit => `Read the brief at \`${args.base}/${unit}.md\` completely and carry it out exactly. The brief names the source files to read and the single target file to write. Everything you need is in the brief.`
const ok = r => typeof r === 'string' && /^\s*done\b/i.test(r)
const results = await pipeline(
  args.rows,
  ([unit, m, level]) => agent(prompt(unit), { label: `L${level} ${unit}`, phase: 'Translate', model: MODELS[m] }).catch(() => null),
  (r, [unit, m, level]) => ok(r) ? { unit, level, result: 'done', tier: MODELS[m] }
    : agent(prompt(unit), { label: `retry L${level} ${unit}`, phase: 'Retry', model: 'sonnet' })
        .then(r2 => ({ unit, level, tier: 'sonnet-retry', result: ok(r2) ? 'done' : String(r2 || 'no reply').slice(0, 300), first: String(r || 'no reply').slice(0, 300) }))
)
const rows = results.map((r, i) => r || { unit: args.rows[i][0], level: args.rows[i][2], result: 'failed' })
const notDone = rows.filter(r => r.result !== 'done')
const retried = rows.filter(r => r.tier === 'sonnet-retry')
log(`${rows.length - notDone.length}/${rows.length} done, ${retried.length} retried, ${notDone.length} not done`)
return { total: rows.length, done: rows.length - notDone.length, retried, notDone }
