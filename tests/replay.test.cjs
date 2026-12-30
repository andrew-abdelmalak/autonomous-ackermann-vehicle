// Exercise the site script offline. Only the test VM sees fixture rows.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const test = require('node:test');

const site = path.join(__dirname, '../site');
const source = fs.readFileSync(path.join(site, 'app.js'), 'utf8');
const fields = ['ideal', 'noisy', 'filtered'].flatMap(prefix =>
  ['x', 'y', 'theta', 'speed'].map(suffix => `${prefix}_${suffix}`));
const row = fields.map(() => '1').join(',');
const csv = `time_sec,${fields.join(',')}\n0,${row}\n1,${row}`;

async function run(data, reduce = false) {
  const elements = {};
  const requests = [];
  function querySelector(id) {
    return elements[id] ??= {
      style: {}, dataset: {}, classList: { add() {}, remove() {} },
      querySelector, setAttribute(key, value) { this[key] = value; },
      addEventListener(key, handler) { this[key] = handler; }
    };
  }
  const script = data === undefined ? source :
    source.replace('straight: null', "straight: 'data/fixture.csv'");
  vm.runInNewContext(script, {
    document: { documentElement: querySelector('html'), querySelector,
      querySelectorAll: () => [], addEventListener() {} },
    window: { matchMedia: () => ({matches: reduce}), addEventListener() {},
      requestAnimationFrame: () => 1, cancelAnimationFrame() {} },
    fetch: async url => {
      requests.push(url);
      return {ok: data !== null, text: async () => data};
    }
  });
  await new Promise(resolve => setImmediate(resolve));
  return {requests, play: elements['#play-button'], card: elements['#replay-card'],
    timeline: elements['#timeline'], figure: elements['#static-plot']};
}

test('no requests without archived exports', async () => {
  const {requests, figure, play} = await run();
  assert.deepEqual(requests, []);
  assert.ok(fs.existsSync(path.join(site, figure.src)));
  assert.ok(play.disabled);
});

test('missing or malformed exports leave playback unavailable', async () => {
  for (const data of [null, 'time_sec\n0\n1', csv + ',', csv.replace('0,1', '0,'),
                      csv.replace('\n1,', '\n0,'), csv.replace('0,1', '0,NaN')]) {
    const {play, timeline, requests} = await run(data);
    assert.deepEqual(requests, ['data/fixture.csv']);
    assert.ok(play.disabled && timeline.disabled);
  }
});

test('valid export allows pause and reduced-motion scrubbing', async () => {
  const {play, card} = await run(csv);
  assert.equal(card.hidden, false);
  assert.equal(play.disabled, false);
  play.click();
  assert.equal(play['aria-pressed'], 'true');
  play.click();
  assert.equal(play['aria-pressed'], 'false');
  const reduced = await run(csv, true);
  assert.ok(reduced.play.disabled && !reduced.timeline.disabled);
});
