import assert from 'node:assert/strict';
import test from 'node:test';
import {createXrCameraFeed} from './wrist-xr-camera.mjs';

const settle = () => new Promise(resolve => setImmediate(resolve));

test('head and both wrists stay in their own tiles through loss, recovery and session exit', async () => {
  const labels = [];
  const draws = [];
  const requests = [];
  let timestamp = 0;
  const context = {
    fillRect() {},
    fillText(label, x, y) { labels.push({label, x, y}); },
    drawImage(bitmap, x, y, width, height) { draws.push({id: bitmap.id, x, y, width, height}); },
  };
  const feed = createXrCameraFeed({
    canvas: {getContext: () => context},
    now: () => timestamp,
    fetchFrame: (id, signal) => new Promise((resolve, reject) => requests.push({id, signal, resolve, reject})),
  });
  function tick(time) {
    timestamp = time;
    feed.update();
  }
  function resolve(request) {
    const bitmap = {id: request.id, width: 640, height: 480, closed: false, close() { this.closed = true; }};
    request.resolve(bitmap);
    return bitmap;
  }
  tick(0); tick(50); tick(100);
  tick(100);
  assert.deepEqual(requests.map(request => request.id), ['head', 'left-wrist', 'right-wrist']);
  for (const request of requests) resolve(request);
  await settle();
  assert.deepEqual(draws.map(draw => draw.id), ['head', 'left-wrist', 'right-wrist']);
  const [head, left, right] = draws;
  assert.ok(head.y + head.height <= left.y && left.y === right.y);
  assert.ok(left.x + left.width <= right.x);
  assert.ok(head.width > left.width);
  assert.ok(draws.every(draw => Math.abs(draw.width / draw.height - 4/3) < 0.001));
  tick(600); tick(650); tick(700);
  assert.equal(requests.length, 6);
  requests[4].reject(Error('camera unplugged'));
  resolve(requests[3]); resolve(requests[5]);
  await settle();
  tick(900);
  assert.equal(requests.filter(request => request.id === 'left-wrist').length, 3);
  assert.equal(labels.at(-1).label, '左腕画面中断');
  const count = draws.length;
  for (let time = 950; time <= 1200; time += 50) tick(time);
  const recovering = requests.slice(6).filter(request => request.id === 'left-wrist');
  assert.equal(recovering.length, 1);
  resolve(recovering[0]);
  await settle();
  assert.equal(draws.length, count + 1);
  assert.equal(draws.at(-1).id, 'left-wrist');
  tick(1800);
  const expired = resolve(requests[6]);
  await settle();
  assert.ok(expired.closed);
  assert.equal(draws.length, count + 1);
  feed.close();
  for (const request of requests.slice(7).filter(request => request !== recovering[0])) {
    assert.ok(request.signal.aborted);
    const late = resolve(request);
    await settle();
    assert.ok(late.closed);
  }
  const requestCount = requests.length;
  tick(3000);
  assert.equal(requests.length, requestCount);
  assert.equal(draws.length, count + 1);
});
