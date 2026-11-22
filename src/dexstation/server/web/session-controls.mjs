// Pure projection shared by the header and plugin-registered session controls.
export function sessionControlState(status, choices = {}, catalog) {
 const active = ['starting','running','stopping'].includes(status.session_state);
 const result = {active, disabled:active, values:active ? {...(status.session_options || {})} : {...choices}};
 if(catalog){
  result.sources=catalog.sources_by_mode?.[status.mode||catalog.mode]||catalog.sources;
  const source=active?(status.session_options?.source??status.source):result.values.source;
  const mode=status.mode||catalog.mode;
  const external=active&&mode!=='real_robot'&&typeof source==='string'&&source.trim();
  if(external&&!result.sources.includes(source))result.sources=[...result.sources,source];
  result.values.source=result.sources.includes(source)?source:
   result.sources.includes(choices.source)?choices.source:
   mode==='real_robot'?result.sources[0]:
   result.sources.includes(catalog.defaults?.source)?catalog.defaults.source:result.sources[0];
 }
 return result;
}
