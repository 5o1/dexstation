import assert from 'node:assert/strict';
import {mount} from '../examples/plugins/minimal_task/src/minimal_task/web/hello.mjs';

const children = [];
const root = {ownerDocument: {createElement: () => ({textContent: ''})}, append: node => children.push(node)};
let update;
mount(root, {subscribe(callback) { update = callback; callback(undefined); }});
assert.equal(children[0].textContent, 'Waiting for task state');
update({cell_state: {hello: {message: 'Hello from a task plugin!'}}});
assert.equal(children[0].textContent, 'Hello from a task plugin!');
