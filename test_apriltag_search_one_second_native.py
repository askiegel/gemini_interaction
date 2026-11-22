"""Full existing Runtime/native path with fake camera, HTTP and C++ guard only."""
import json
import pytest
from test_apriltag_search_proof_native import native_runtime
from test_champ_heartbeat import gate, rig
from champ_heartbeat import START
from test_marvin_apriltag import frame, image


@pytest.mark.parametrize('fetch_seconds', [.05, .20])
def test_two_searches_then_camera_acquisition_with_verified_native_stop(tmp_path,monkeypatch,rig,fetch_seconds):
    import urllib.request
    rt,manager,requests=native_runtime(tmp_path,monkeypatch,rig)
    g,node,_,_=rig
    original=urllib.request.urlopen
    def transport(req,**kw):
        # Hypothetical HTTP delays, not a measurement from the live robot.
        if req.full_url.endswith('/status'):g.clock.sleep(.04)
        elif req.full_url.endswith('/stop'):g.clock.sleep(.07)
        elif req.full_url.endswith('/motion'):g.clock.sleep(.04)
        return original(req,**kw)
    monkeypatch.setattr('urllib.request.urlopen',transport)
    select=rt.behavior_manager.set_marvin_target_mode
    def mode(value):
        select(value)
        if value=='apriltag':
            pictures=[image(None),image(size=60),image(size=160)]
            def fetch():
                starts=sum(p['operation']==START for p in node.messages)
                # Vary SEARCH evidence latency only; pursuit/arrival keeps the
                # original quick camera fixture and its unchanged freshness.
                g.clock.sleep(fetch_seconds if starts<2 else .05)
                return frame(pictures[0 if starts<2 else 1 if starts==2 else 2],stamp=g.clock())
            rt.behavior_manager._marvin_apriltag_observer.fetch_frame=fetch
    rt.behavior_manager.set_marvin_target_mode=mode
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    starts=[p for p in node.messages if p['operation']==START]
    assert len(starts)==3 and result['actions_executed']==3 and result['search_turns']==2
    assert [p['angular_z'] for p in starts]==[.8,.8,0.]
    assert starts[-1]['linear_x']==.15
    actions=result['history']
    first=actions[0]['result']['approach_result']['forward_result']
    gap=(starts[1]['start_ns']-first['stop_certificate']['evaluated_ns'])/1e9
    # No artificial minimum pause: required observations and native guards own dispatch.
    assert 0<gap<1.3,gap
    if fetch_seconds==.05: assert gap<.5
    assert all(h['result']['bridge_stop_confirmed'] and h['result']['full_step_completed'] for h in actions)
    assert all(h['result']['approach_result']['forward_result']['stop_certificate']['last_request_accepted'] for h in actions)
    assert g.last['gait_zero'] and not g.last['active'] and not manager.current
    assert rt.get_status()['runtime_state']=='IDLE'
    (tmp_path/'search-turnaround-native-simulation.json').write_text(json.dumps(dict(
        fetch_seconds=fetch_seconds,simulated_gap_seconds=gap,result=result),indent=2))


@pytest.mark.parametrize('fault',['frozen','stale','missing'])
def test_unusable_post_search_camera_never_allows_second_native_start(tmp_path,monkeypatch,rig,fault):
    rt,manager,requests=native_runtime(tmp_path,monkeypatch,rig)
    g,node,_,_=rig
    select=rt.behavior_manager.set_marvin_target_mode
    def mode(value):
        select(value)
        if value=='apriltag':
            count=[0];last=[None];picture=image(None)
            def fetch():
                g.clock.sleep(.05)
                if any(p['operation']==START for p in node.messages):
                    count[0]+=1
                    if count[0]>2:
                        if fault=='missing':raise TimeoutError('offline camera unavailable')
                        if fault=='frozen':return last[0]
                        return frame(picture,stamp=g.clock(),age=2.)
                last[0]=frame(picture,stamp=g.clock());return last[0]
            rt.behavior_manager._marvin_apriltag_observer.fetch_frame=fetch
    rt.behavior_manager.set_marvin_target_mode=mode
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['state']==('BLOCKED' if fault=='missing' else 'REVERIFY_REQUIRED'),result['reason']
    if fault=='missing': assert result['reason']=='marvin_motion_observation_stale'
    assert result['search_turns']==result['actions_executed']==1
    assert len([p for p in node.messages if p['operation']==START])==1
    assert result['stop_result']['ok'] and g.last['gait_zero'] and not g.last['active']
    assert not manager.current and not manager.latched
