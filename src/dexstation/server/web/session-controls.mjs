// Pure projection shared by the header and plugin-registered session controls.
export function sessionControlState(status, choices = {}) {
 const active = ['starting','running','stopping'].includes(status.session_state);
 return {active, disabled:active, values:active ? {...(status.session_options || {})} : {...choices}};
}
