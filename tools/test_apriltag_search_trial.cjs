// All fetch/DOM objects are fake. No socket, subprocess, hardware or service I/O.
const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const source = fs.readFileSync(__dirname + '/apriltag_search_trial.js', 'utf8');

function rig() {
    const calls = [], listeners = {};
    function control(name) {
        return {checked: false, addEventListener(event, fn) { listeners[name + ':' + event] = fn; }};
    }
    const live = control('live'), stop = control('stop');
    const window = {location: {origin: 'http://localhost:8765'},
        document: {getElementById(id) {return {liveMode: live, stopButton: stop}[id];}},
        console: {error() {}},
        fetch: async (url, options) => {
            calls.push({url, body: JSON.parse(options.body)});
            return {ok: true, json: async () => ({ok: true,
                proof_state: url.endsWith('rearm') ? 'ARMED' : 'COMPLETE_DISARMED'})};
        }};
    vm.runInNewContext(source, {window});
    return {window, live, calls, listeners, client: window.MaydaySearchTrial};
}

test('loading never fetches or enables Live Motion', () => {
    const r = rig(); assert.equal(r.calls.length, 0); assert.equal(r.live.checked, false);
});
test('disabled Live Motion cannot dispatch or rearm', async () => {
    const r = rig();
    await assert.rejects(r.client.step(.25), /Live Motion is disabled/);
    await assert.rejects(r.client.rearm(), /Live Motion is disabled/);
    assert.equal(r.calls.length, 0);
});
test('turning off idle Live Motion does not spend an unused action opportunity', async () => {
    const r = rig();
    r.listeners['live:change']();
    r.live.checked = true;
    await r.client.step(.25);
    assert.equal(r.calls.length, 1);
});
for (const seconds of [.25, .5, 1.]) {
    test('one fixed SEARCH profile at ' + seconds, async () => {
        const r = rig(); r.live.checked = true;
        await r.client.step(seconds);
        assert.deepEqual(r.calls, [{url: 'http://127.0.0.1:8770/find-marvin/live-proof-step',
            body: {max_physical_actions: 1, profile: 'apriltag_left_search', duration: seconds, execute: true}}]);
        await assert.rejects(r.client.step(seconds), /consumed/);
        assert.equal(r.calls.length, 1);
        await r.client.rearm(); // Existing explicit rearm, never automatic.
        assert.equal(r.calls[1].url, 'http://127.0.0.1:8770/find-marvin/live-proof-rearm');
        assert.equal(r.calls.length, 2); // rearm itself does not dispatch a step.
    });
}
test('arbitrary or nonnumeric duration cannot dispatch', async () => {
    const r = rig(); r.live.checked = true;
    for (const value of [true, '.25', NaN, Infinity, 0, -.25, .75, 1.01]) {
        await assert.rejects(r.client.step(value), /Only/);
    }
    assert.equal(r.calls.length, 0);
});
test('pending request cannot duplicate, Live Motion disable uses existing STOP', async () => {
    const r = rig(); r.live.checked = true;
    let finish;
    r.window.fetch = (url, options) => {
        r.calls.push({url, body: JSON.parse(options.body)});
        if (url === '/stop') return Promise.resolve({ok: true, json: async () => ({ok: true})});
        return new Promise(resolve => { finish = resolve; });
    };
    const action = r.client.step(.5);
    await assert.rejects(r.client.step(.5), /pending/);
    r.live.checked = false;
    r.listeners['live:change']();
    assert.equal(r.calls.length, 2);
    assert.equal(r.calls[1].url, '/stop');
    finish({ok: true, json: async () => ({ok: true, proof_state: 'COMPLETE_DISARMED'})});
    await action;
    r.live.checked = true;
    await assert.rejects(r.client.rearm(), /No verified/);
});
test('failed response never retries or rearms', async () => {
    const r = rig(); r.live.checked = true;
    r.window.fetch = async () => {throw new Error('offline transport error');};
    await assert.rejects(r.client.step(1.), /offline transport/);
    await assert.rejects(r.client.step(1.), /consumed/);
    await assert.rejects(r.client.rearm(), /No verified/);
});
test('STOP button cancellation prevents a late response from permitting rearm', async () => {
    const r = rig(); r.live.checked = true;
    let finish;
    r.window.fetch = () => new Promise(resolve => {finish = resolve;});
    const action = r.client.step(1.);
    r.listeners['stop:click']();
    finish({ok: true, json: async () => ({ok: true, proof_state: 'COMPLETE_DISARMED'})});
    await action;
    await assert.rejects(r.client.rearm(), /No verified/);
});
