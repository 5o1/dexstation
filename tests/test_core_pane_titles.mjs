import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import test from 'node:test';

// Core panes carry their title as a .pane-label child (plugin cells get theirs from task-cells.mjs).
test('every core pane in the page has a title label', () => {
 const html = readFileSync(new URL('../src/dexstation/server/web/index.html', import.meta.url), 'utf8');
 const panes = [...html.matchAll(/<section\b[^>]*class="[^"]*\b(?:video|info|web)-pane\b[^"]*"[^>]*>([\s\S]*?)<\/section>/g)];
 assert.ok(panes.length >= 3, 'expected the core panes');
 for (const [tag, body] of panes) {
  const label = body.match(/<span class="pane-label">([^<]+)<\/span>/);
  assert.ok(label && label[1].trim(), `pane without a title: ${tag.slice(0, 80)}`);
 }
});
