import test from 'node:test';
import assert from 'node:assert/strict';
import {bannerText, glyph, spokenCue} from '../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/qte.mjs';

test('QTE prompts identify the control, direction, and requested action', () => {
 assert.equal(glyph({control:'ls', target_theta_rad:Math.PI / 2}), 'LS ↑');
 assert.equal(glyph({control:'dpad_left'}), 'D-pad ←');
 assert.equal(spokenCue({control:'a', kind:'press_n', n:1}), 'A');
 assert.equal(spokenCue({control:'b', kind:'press_n', n:10}), '10 presses, B');
 assert.equal(spokenCue({control:'lt', kind:'hold_t', t:1}), 'Hold LT');
});

test('the same-screen banner shows only the pending cue', () => {
 const cue = {trial_id:'t1', control:'a', kind:'press_n', n:1, t_c:10, T_w:0.2};
 const base = {current:cue, verdicts:[], complete:false};
 assert.equal(bannerText({...base, now_s:9.5, window_open:false}), 'A · Press ×1 · in 0.500 s');
 assert.equal(bannerText({...base, now_s:10.05, window_open:true}), 'A · Press ×1 · 0.150 s left');
 assert.equal(bannerText({...base, now_s:10.3, window_open:false}), 'A · Press ×1');
 assert.equal(bannerText({...base, now_s:10.3, window_open:false, verdicts:[{trial_id:'t1'}]}), null);
 assert.equal(bannerText({...base, complete:true, now_s:11}), null);
 assert.equal(bannerText({current:null, verdicts:[]}), null);
 const hold = {trial_id:'t2', control:'ls', target_theta_rad:Math.PI, kind:'hold_t', t:1.5, t_c:20, T_w:0.318};
 assert.equal(bannerText({current:hold, verdicts:[], complete:false, now_s:20.1, window_open:true}), 'LS ← · Hold 1.50 s · 0.218 s left');
});
