"use strict";
const {test} = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const html = fs.readFileSync(__dirname + "/voice_relay/index.html", "utf8");
const code = html.slice(html.indexOf("    function findMarvinReadiness("),
    html.indexOf("    function marvinRotationalPreflight("));
function setup() {
    const mode = {value: "apriltag"};
    const context = vm.createContext({document: {getElementById: () => mode}});
    vm.runInContext(code, context);
    return {mode, context, status: {
        runtime: {connected:true, running:true, state:"IDLE", last_error:null,
            lidar:{valid:false, reason:"stale"},
            forward_interlock:{configured:true, monitor_running:true,
                bounded_active_lidar_owner:"robot_bridge", active_forward:false,
                pending_forward:false, stop_pending:false, last_stop_error:null}},
        missions:{active:null, queue_count:0},
        robot:{connected:true, status:"READY", ros_ready:true,
            motion:{linear_x:0, angular_z:0, streaming:false}}
    }};
}
test("AprilTag button uses native readiness; legacy and physical test controls retain local preflight", () => {
    const {context,mode,status} = setup();
    assert.equal(context.findMarvinMissionPreflight(status).safe,true);
    assert.equal(context.findMarvinPreflight(status).safe,false);
    assert.equal(context.marvinOneStepPreflight(status).safe,false);
    mode.value="gemini";
    assert.equal(context.findMarvinMissionPreflight(status).safe,false);
});
test("AprilTag preflight still refuses pending commands, STOP failures, active missions and missing native guard", () => {
    for (const fault of ["pending", "stop", "mission", "authority", "notReady"]) {
        const {context,status} = setup();
        const i=status.runtime.forward_interlock;
        if(fault==="pending") i.pending_forward=true;
        if(fault==="stop") i.last_stop_error="STOP unknown";
        if(fault==="mission") status.missions.active={mission_id:"current"};
        if(fault==="authority") i.bounded_active_lidar_owner="cognitive";
        if(fault==="notReady") status.robot.status="BUSY";
        assert.equal(context.findMarvinMissionPreflight(status).safe,false,fault);
    }
});
