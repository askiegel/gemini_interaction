"""Current real Runtime/client/Bridge/native guard; fake camera and HTTP only."""
import json
import pytest
from test_apriltag_search_proof_native import native_runtime
from test_champ_heartbeat import gate,rig
from champ_heartbeat import START
from test_marvin_apriltag import frame,image


@pytest.mark.parametrize('fetch_seconds',[.02,.05,.20])
@pytest.mark.parametrize('misses_after_forward',[0,1,3])
def test_search_and_forward_turnaround_requires_fresh_camera_and_native_zero(tmp_path,monkeypatch,rig,fetch_seconds,misses_after_forward):
    import urllib.request
    rt,manager,requests=native_runtime(tmp_path,monkeypatch,rig)
    g,node,_,_=rig;original=urllib.request.urlopen
    def transport(req,**kw):
        if req.full_url.endswith('/status'):g.clock.sleep(.04)
        elif req.full_url.endswith('/stop'):g.clock.sleep(.07)
        elif req.full_url.endswith('/motion'):g.clock.sleep(.04)
        return original(req,**kw)
    monkeypatch.setattr('urllib.request.urlopen',transport)
    select=rt.behavior_manager.set_marvin_target_mode
    def mode(value):
        select(value)
        if value=='apriltag':
            rt.behavior_manager._marvin_apriltag_observer.poll_seconds=rt.behavior_manager.MARVIN_POST_TURN_FRAME_POLL_SECONDS
            pictures=[image(None),image(size=60),image(size=160)]
            post_forward_calls=[0]
            def fetch():
                starts=sum(p['operation']==START for p in node.messages)
                g.clock.sleep(fetch_seconds if starts<4 else .05)
                missed=False
                if starts==3:
                    post_forward_calls[0]+=1
                    missed=3<=post_forward_calls[0]<3+misses_after_forward
                return frame(pictures[0 if starts<2 or missed else 1 if starts<4 else 2],stamp=g.clock())
            rt.behavior_manager._marvin_apriltag_observer.fetch_frame=fetch
    rt.behavior_manager.set_marvin_target_mode=mode
    rt.submit_intent(dict(intent='FIND_OBJECT',target='marvin',marvin_target_mode='apriltag'))
    result=rt.run_once()
    assert result['state']=='SAFE_APPROACH_COMPLETE',result['reason']
    starts=[x for x in node.messages if x['operation']==START]
    assert len(starts)==result['actions_executed']==4 and result['search_turns']==2
    assert [x['angular_z'] for x in starts]==[.8,.8,0.,0.]
    assert [x['linear_x'] for x in starts]==[0.,0.,.15,.15]
    assert len({x['generation'] for x in starts})==4
    gaps={}
    for label,index in [('SEARCH',0),('FORWARD',2)]:
        a=result['history'][index]['result'];b=result['history'][index+1]['result']
        native=a['approach_result']['forward_result'];next_native=b['approach_result']['forward_result']
        assert a['bridge_stop_confirmed'] and a['full_step_completed']
        assert native['stop_certificate']['last_request_accepted'] and native['controller_gait_zero']
        assert native['stop_certificate']['evaluated_ns']<next_native['start_ns']
        gaps[label]=(next_native['start_ns']-native['stop_certificate']['evaluated_ns'])/1e9
        assert all(t['source_frame_stamp_ns']>native['deadline_ns'] for t in result['history'][index+1]['observation']['apriltag_support'])
    assert all(p['deadline_ns']-p['start_ns']==1_000_000_000 for p in starts)
    assert result['stop_result']['ok'] and len(result['safe_approach_evidence']['visual_frames'])==3
    assert g.last['gait_zero'] and not g.last['active'] and not manager.current
    assert rt.get_status()['runtime_state']=='IDLE'
    # These delays are hypothetical. Source-independent safety assertions above
    # also run against the deployed source during the comparison replay.
    if rt.behavior_manager.MARVIN_APRILTAG_POST_SEARCH_ABSENCE_SECONDS==0:
        if fetch_seconds<=.05:
            assert gaps['SEARCH']<.5
            if misses_after_forward==0:assert gaps['FORWARD']<.5
        else:assert gaps['SEARCH']>.5 and gaps['FORWARD']>.5
    (tmp_path/'evidence-ready-native-replay.json').write_text(json.dumps(dict(
        fetch_seconds=fetch_seconds,misses_after_forward=misses_after_forward,gaps=gaps,
        minimum_search_dwell=rt.behavior_manager.MARVIN_APRILTAG_POST_SEARCH_ABSENCE_SECONDS,
        result=result,measurement='fake transport/clock;not physical improvement'),indent=2))
