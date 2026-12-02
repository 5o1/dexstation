import test from 'node:test';
import assert from 'node:assert/strict';
import {glyph, spokenCue} from '../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/qte.mjs';

test('QTE prompts identify the control, direction, and requested action', () => {
 assert.equal(glyph({control:'ls', target_theta_rad:Math.PI / 2}), 'LS ↑');
 assert.equal(glyph({control:'dpad_left'}), 'D-pad ←');
 assert.equal(spokenCue({control:'a', kind:'press_n', n:1}), 'A');
 assert.equal(spokenCue({control:'b', kind:'press_n', n:10}), '10 presses, B');
 assert.equal(spokenCue({control:'lt', kind:'hold_t', t:1}), 'Hold LT');
});
