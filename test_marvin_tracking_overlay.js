"use strict";
const {test} = require("node:test");
const assert = require("node:assert/strict");
const vm = require("node:vm");
const fs = require("node:fs");
const context = vm.createContext({window: {}, document: {addEventListener() {}}, performance: {now: () => 100}});
vm.runInContext(fs.readFileSync(__dirname + "/voice_relay/marvin_tracking.js", "utf8"), context);
const geometry = context.window.MaydayMarvinOverlay.geometry;
function fixture() {
    return [{source: "runtime_opencv_marvin", diagnostic_only: true,
        age_ms: 20, receivedAt: 100, source_frame_stamp_ns: "1792189147522410545",
        image_width: 640, image_height: 480, quality: .9987,
        bbox: {x1: 162, y1: 0, x2: 442, y2: 393}},
        {stamp: "1792189147522410545", advancedAt: 100, width: 640, height: 480}];
}
test("actual source coordinates scale and account for letterboxing", () => {
    const [t, f] = fixture();
    const b = geometry(t, f, 120, 640, 480);
    assert.equal(b.x, 162); assert.equal(b.width, 280); assert.equal(b.height, 393);
    const small = geometry(t, f, 120, 320, 240);
    assert.equal(small.x, 81); assert.equal(small.width, 140);
    const wide = geometry(t, f, 120, 1000, 480);
    assert.equal(wide.x, 342); assert.equal(wide.y, 0);
    const tall = geometry(t, f, 120, 640, 600);
    assert.equal(tall.x, 162); assert.equal(tall.y, 60);
});
test("tracker loss and old or mismatched source frames hide the box", () => {
    const [t, f] = fixture();
    assert.equal(geometry(null, f, 120, 640, 480), null);
    assert.equal(geometry(t, f, 580, 640, 480), null);
    assert.equal(geometry(t, {...f, advancedAt: -500}, 120, 640, 480), null);
    assert.equal(geometry(t, {...f, stamp: "1792189147522410544"}, 120, 640, 480), null);
    assert.equal(geometry(t, {...f, stamp: "1792189147772410546"}, 120, 640, 480), null);
    assert.equal(geometry(t, {...f, width: 1280}, 120, 640, 480), null);
    assert.equal(geometry(t, {...f, stamp: null}, 120, 640, 480), null);
});
test("fresh camera polling cannot renew old tracker evidence", () => {
    const [t, f] = fixture();
    assert.equal(geometry(t, {...f, advancedAt: 590}, 600, 640, 480), null);
});
test("repeated camera identity cannot remain visible after freeze expiry", () => {
    const [t, f] = fixture();
    assert.equal(geometry({...t, receivedAt: 590}, f, 600, 640, 480), null);
});
test("unrelated detector output, bad quality and malformed boxes are hidden", () => {
    const [t, f] = fixture();
    for (const patch of [{source: "yolo"}, {quality: .79}, {quality: NaN},
        {bbox: {x1: -1, y1: 0, x2: 2, y2: 3}}, {age_ms: null}]) {
        assert.equal(geometry({...t, ...patch}, f, 120, 640, 480), null);
    }
});
