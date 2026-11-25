export const meta = {
  name: 'port-dispatch',
  description: 'Dispatch one agent per brief with the one-sentence prompt (reviews, test fixers, any gate table)',
  whenToUse: 'For any gate dispatch table: pass {rows: [[label, model, briefPath], ...]}',
  phases: [{ title: 'Dispatch', detail: 'one agent per brief' }],
}
const out = await parallel(args.rows.map(([label, model, brief]) => () =>
  agent(`Read the brief at \`${brief}\` completely and carry it out exactly.`, { label, phase: 'Dispatch', model })
    .then(r => ({ label, result: String(r || 'no reply').slice(0, 200) }))))
return out.map((r, i) => r || { label: args.rows[i][0], result: 'failed' })
