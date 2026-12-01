import assert from 'node:assert/strict';
import { test } from 'node:test';
import { VisionPipeline } from '../../src/vision/vision.js';

function pipeline() {
  const value = Object.create(VisionPipeline.prototype);
  Object.assign(value, { running: true, disposed: false, paused: true, pauseRequested: true,
    captureUsers: new Set(), captureTimer: null, sim: { ballFollower: { active: false, starting: false } },
    scheduled: 0, scheduleCapture() { this.scheduled++; } });
  return value;
}

test('an active capture consumer survives local pause; release restores the hidden view', () => {
  const p = pipeline(), release = p.acquireCapture();
  assert.equal(p.paused, false);
  p.pause(); assert.equal(p.paused, false);
  release(); assert.equal(p.paused, true); assert.equal(p.captureUsers.size, 0);
  release(); assert.equal(p.captureUsers.size, 0);
});

test('multiple consumers retain capture until the last release', () => {
  const p = pipeline(), first = p.acquireCapture(), second = p.acquireCapture();
  p.pause(); first(); assert.equal(p.paused, false);
  second(); assert.equal(p.paused, true);
});

test('local resume and active ball following retain their original behavior', () => {
  const p = pipeline(), release = p.acquireCapture();
  p.resume(); release(); assert.equal(p.paused, false);
  p.sim.ballFollower.active = true; p.pause(); assert.equal(p.paused, false);
  p.sim.ballFollower.active = false; p.pause(); assert.equal(p.paused, true);
  p.resume(); assert.equal(p.paused, false);
  p.disposed = true; assert.throws(() => p.acquireCapture(), /не запущена/);
});
