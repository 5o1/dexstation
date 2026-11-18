export function mount(root, api) {
  const label = root.ownerDocument.createElement('p');
  root.append(label);
  api.subscribe(task => {
    label.textContent = task?.cell_state?.hello?.message ?? 'Waiting for task state';
  });
}
