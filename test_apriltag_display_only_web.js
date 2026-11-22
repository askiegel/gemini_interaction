"use strict";
const {test} = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");

test("live LiDAR widget draws advancing scans during the supervised demo without control requests", async () => {
    const source = fs.readFileSync(__dirname + "/voice_relay/operator_console.js", "utf8")
        .split("/* Live read-only LD06 visualization */")[1]
        .split("/* Minimal guarded localization buttons */")[0];
    const elements = new Map();
    const points = [], requests = [];
    const drawing = new Proxy({}, {get: (target, key) => key === "arc" ?
        (...args) => {if (args[2] === 2.2) points.push(args.slice(0, 2));} : () => {}});
    function element(id) {
        if (!elements.has(id)) elements.set(id, {textContent: "", hidden: false,
            classList: {contains: () => true}, clientWidth: 640, clientHeight: 480,
            width: 640, height: 480, getContext: () => drawing});
        return elements.get(id);
    }
    let sequence = 0, poll;
    const window = {
        devicePixelRatio: 1,
        setInterval: (callback, milliseconds) => {assert.equal(milliseconds, 125); poll = callback; return 1;},
        clearInterval: () => {}, addEventListener: () => {},
        MaydayTelemetry: {fetch: async (url, options) => {
            requests.push({url, options}); sequence++;
            return {ok: true, json: async () => ({ok: true, telemetry: {
                available: true, acquisition_sequence: sequence, source_stamp_ns: sequence,
                age_seconds: .01, scan: {frame_id: "lidar_link", angle_min: 0,
                    angle_increment: .1, range_min: .03, range_max: 8, scan_time: .1,
                    sample_count: 1, valid_sample_count: 1, ranges: [sequence]}}})};
        }},
    };
    vm.runInNewContext(source, {window, document: {readyState: "complete", getElementById: element}, console});
    await new Promise(setImmediate);
    assert.equal(element("lidarStatusPill").textContent, "LiDAR Live");
    assert.equal(points.length, 1);
    await poll();
    assert.equal(points.length, 2);
    assert.notDeepEqual(points[0], points[1]);
    assert.equal(element("lidarConnection").textContent, "Connected");
    assert.equal(requests.length, 2);
    assert.ok(requests.every(r => r.url === "/dashboard/lidar" && !r.options.method));
    const html = fs.readFileSync(__dirname + "/voice_relay/index.html", "utf8");
    assert.match(html, /AprilTag 36h11 · ID 0 · LiDAR display only/);
});
