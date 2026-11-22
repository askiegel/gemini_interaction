"""Offline native watchdog/generated ROS messages; never DDS or robot I/O."""
import pytest
from champ_heartbeat import HeartbeatCommands, START, HEARTBEAT, STOP, EMERGENCY
from champ_ros_adapter import ChampTransport
from test_champ_heartbeat import rig, gate, clear_lidar


def callback_between_status_and_ack(rig):
    """Capture pre-START zero, deliver accepted START, then return old tuple."""
    g,node,adapter,manager=rig
    emit=node.emit
    snapshot=adapter.snapshot
    pending=[]
    def defer_start():
        if node.messages and node.messages[-1]['operation']==START and not pending:
            pending.append('staged')
            return
        emit()
    def race():
        if pending==['staged']:
            old=ChampTransport.snapshot(adapter)
            emit()  # Real C++ accepted generation reaches the callback here.
            pending.append('delivered')
            return old
        return snapshot()
    node.emit=defer_start
    adapter.snapshot=race
    return pending


def test_retained_generation_32_start_ack_does_not_compare_pre_start_generation_31(rig):
    g,node,adapter,manager=rig
    # Explicit simulated prefix: all31completed credits, same fresh native epoch.
    for _ in range(31):
        assert manager.execute(.15,0.,0.,.05)['completed_progress_credit']
    pending=callback_between_status_and_ack(rig)
    result=manager.execute(.15,0.,0.,.1035267087806378)
    assert pending==['staged','delivered']
    assert result['generation']==32
    assert result['state']=='completed', result
    assert result['controller_gait_zero'] and result['completed_progress_credit']
    assert not manager.latched
    assert len([p for p in node.messages if p['operation']==START])==32


@pytest.mark.parametrize('fault',['older_then_fresh','stale_then_fresh','frozen_old','missing'])
def test_current_owner_is_not_inferred_from_pre_acceptance_or_expired_samples(rig,fault):
    g,node,adapter,manager=rig
    assert manager._synchronize()[0]
    old=ChampTransport.snapshot(adapter)
    snapshot=adapter.snapshot
    seen=[]
    def delayed():
        if manager.current and not manager.current['retired']:
            seen.append(1)
            if fault=='missing':return None,0
            if fault=='frozen_old' or len(seen)<=2:
                state,receipt=old
                if fault=='stale_then_fresh':receipt=g.clock()-250_000_000
                return dict(state),receipt
        return snapshot()
    adapter.snapshot=delayed
    result=manager.execute(.15,0.,0.,.1035267087806378)
    assert seen
    if fault in {'older_then_fresh','stale_then_fresh'}:
        assert result['state']=='completed' and not manager.latched,result
    else:
        assert result['state']=='uncertain' and manager.latched
        assert result['reason']=='controller_ack_timeout'
        assert result['controller_gait_zero']
    assert result['reason']!='controller_command_owner_changed'


@pytest.mark.parametrize('takeover',['epoch','generation','session'])
@pytest.mark.parametrize('when',['before_status','after_acceptance_lookup'])
def test_real_changed_owner_or_controller_still_quarantines(rig,takeover,when):
    from test_champ_heartbeat import Gate
    g,node,adapter,manager=rig
    replacement=[]
    def intervene(p):
        if p['operation']!=START:return
        node.hook=None
        if takeover=='epoch':
            assert g.send(g.packet(EMERGENCY))['accepted']
            assert g.sync(bridge_epoch='foreign-owner')['accepted']
        elif takeover=='generation':
            assert g.send(dict(p,operation=STOP,sequence=2,issued_ns=g.clock(),linear_x=0.))['accepted']
            g.clock.sleep(.000000001)
            assert g.start(generation=p['generation']+1)['accepted']
        else:
            g.close();other=Gate(g.clock,session='different-controller')
            node.gate=other;replacement.append(other)
        node.emit()
    if when=='before_status':
        node.hook=intervene
    else:
        lookup=adapter.acknowledgement
        changed=[]
        def accept_then_change(p):
            accepted=lookup(p)
            if accepted and p['operation']==START and not changed:
                changed.append(True);intervene(p)
            return accepted
        adapter.acknowledgement=accept_then_change
    try:
        result=manager.execute(.15,0.,0.,.5)
        assert result['state']=='uncertain' and manager.latched
        assert result['reason']==('controller_restarted' if takeover=='session' else 'controller_command_owner_changed')
        assert not result['completed_progress_credit']
        if takeover=='generation':
            assert g.last['active'] # Unaccounted successor is not claimed stopped.
            assert not result['controller_gait_zero']
        count=len(node.messages)
        assert not manager.execute(.15,0.,0.,.1)['transport_attempted']
        assert len(node.messages)==count
    finally:
        for other in replacement:other.close()
        if replacement:g.close=lambda:None


def test_missing_stop_ack_remains_quarantined_even_after_later_emergency_zero(rig):
    g,node,adapter,manager=rig
    emit=node.emit
    def missing():
        if node.messages and node.messages[-1]['operation']==STOP:
            g.tick();return # Native zero applies, but its acknowledgment is lost.
        emit()
    node.emit=missing
    result=manager.execute(.15,0.,0.,.1035267087806378)
    assert result['state']=='uncertain' and manager.latched
    assert not result['controller_gait_zero'] and not result['completed_progress_credit']
    assert not g.last['active'] and g.last['gait_zero']
    emit()  # A genuinely new native zero observation, not the lost cached ACK.
    assert manager.emergency_stop()['ok']
    assert manager.latched # HTTP/native zero is not a reset/ownership proof.
    before=len(node.messages)
    assert not manager.execute(.15,0.,0.,.1)['transport_attempted']
    assert len(node.messages)==before


def test_cancellation_between_ack_and_refreshed_status_cannot_restore_authority(rig):
    g,node,adapter,manager=rig
    lookup=adapter.acknowledgement
    stopped=[]
    def cancel(p):
        accepted=lookup(p)
        if accepted and p['operation']==START and not stopped:
            stopped.append(manager.emergency_stop())
        return accepted
    adapter.acknowledgement=cancel
    result=manager.execute(.15,0.,0.,.5)
    assert stopped[0]['ok']
    assert result['state']=='interrupted' and result['reason']=='command_cancelled'
    assert result['controller_gait_zero'] and not result['completed_progress_credit']
    assert not manager.latched
    assert len([p for p in node.messages if p['operation']==START])==1
    emergency=next(i for i,p in enumerate(node.messages) if p['operation']==EMERGENCY)
    assert all(p['operation'] not in (START,HEARTBEAT) for p in node.messages[emergency+1:])


@pytest.mark.parametrize('delay_ns',[249_999_999,250_000_000,250_000_001])
def test_refreshed_status_cannot_extend_original_ack_deadline(rig,delay_ns):
    g,node,adapter,manager=rig
    assert manager._synchronize()[0]
    g.clock.sleep(.000000001)
    assert g.start(deadline_ns=g.clock()+100_000_000)['accepted']
    node.emit();packet=g.start_packet
    lookup=adapter.acknowledgement
    delayed=[]
    def delay(p):
        accepted=lookup(p)
        if accepted and not delayed:
            delayed.append(True);g.clock.sleep(delay_ns/1e9)
        return accepted
    adapter.acknowledgement=delay
    before=g.clock()
    ok,why=manager._ack(packet)
    assert delayed and g.clock()-before==delay_ns
    assert ok is (delay_ns<250_000_000)
    assert why==('command_deadline_expired' if ok else 'controller_ack_timeout')


def resolved_but_quarantined(rig):
    """Retained failure shape; real START and scoped zero, unresolved reply."""
    g,node,adapter,manager=rig
    ack=manager._ack
    def uncertain(p,**kw):
        result=ack(p,**kw)
        if p['operation']==START and result[0]:
            return False,'controller_command_owner_changed'
        return result
    manager._ack=uncertain
    result=manager.execute(.15,0.,0.,.1035267087806378)
    assert result['state']=='uncertain' and manager.latched
    assert result['controller_acceptance']['last_request_accepted']
    assert result['stop_certificate']['last_request_accepted'] and result['stop_certificate']['gait_zero']
    assert manager.current is None and manager.stop_request['result'][0]
    # The reviewed procedure waits until the ORIGINAL deadline has expired.
    g.clock.now=result['deadline_ns']+250_000_001
    node.emit()
    assert not g.last['active'] and g.last['gait_zero']
    return result


def test_http_stop_or_same_epoch_sync_cannot_release_original_quarantine(rig):
    g,node,adapter,manager=rig
    resolved_but_quarantined(rig)
    assert manager.emergency_stop()['ok'] and manager.latched
    assert manager._synchronize()[0] and manager.latched
    before=len(node.messages)
    assert not manager.execute(.15,0.,0.,.1)['transport_attempted']
    assert len(node.messages)==before


def test_existing_fresh_instance_zero_sync_restores_native_epoch_without_resume(rig):
    g,node,adapter,old=rig
    result=resolved_but_quarantined(rig)
    assert old.emergency_stop()['ok'] and old.latched
    old_packets=list(node.messages)
    before=len(node.messages)
    # Protocol-only simulation of reviewed instance replacement. No service or
    # runtime integration is installed, and no automatic restart is introduced.
    fresh=HeartbeatCommands(adapter,'host-1',clock=g.clock,sleep=g.clock.sleep,
        lidar_reader=lambda:clear_lidar(g.clock))
    assert fresh.epoch!=old.epoch
    assert fresh.emergency_stop()['ok']
    packet=node.messages[-1]
    assert packet['operation']==EMERGENCY and packet['bridge_epoch']==fresh.epoch
    assert g.last['bridge_epoch']==old.epoch # Emergency zero alone is not SYNC.
    assert fresh._synchronize()==(True,'synchronized')
    sync=node.messages[-1];native=g.last
    assert sync['operation']==0 and sync['bridge_epoch']==packet['bridge_epoch']
    assert all(sync[k]==0 for k in ('generation','sequence','start_ns','deadline_ns','linear_x','linear_y','angular_z'))
    assert native['bridge_epoch']==fresh.epoch and native['synchronized']
    assert native['generation']==native['sequence']==0 and native['gait_zero'] and not native['active']
    assert native['last_request_accepted'] and native['last_request_issued_ns']==sync['issued_ns']
    assert 0<=native['evaluated_ns']-sync['issued_ns']<250_000_000
    assert not fresh.recovery_status()['admission_quarantined']
    assert all(p['operation'] in (EMERGENCY,0) for p in node.messages[before:])
    assert len([p for p in node.messages if p['operation']==START])==1
    for retired in old_packets:
        assert not g.send(retired)['accepted'] or retired['operation']==EMERGENCY
        assert not g.last['active']
        assert g.last['bridge_epoch']==fresh.epoch
    assert old.latched and not result['completed_progress_credit']


@pytest.mark.parametrize('fault',['active','missing','stale_native','stale_receipt','nonzero','gait'])
def test_unknown_or_unsafe_stationary_evidence_cannot_sync_existing_owner(rig,fault):
    g,node,adapter,manager=rig
    resolved_but_quarantined(rig)
    s,receipt=ChampTransport.snapshot(adapter)
    if fault=='active':s['active']=True
    if fault=='missing':s=None
    if fault=='stale_native':s['evaluated_ns']=g.clock()-250_000_000
    if fault=='stale_receipt':receipt=g.clock()-250_000_000
    if fault=='nonzero':s['linear_x']=.15
    if fault=='gait':s['gait_zero']=False
    adapter.snapshot=lambda:(s,receipt)
    before=len(node.messages)
    assert manager._synchronize()==(False,'controller_not_current_and_zero')
    assert manager.latched and len(node.messages)==before


@pytest.mark.parametrize('fault',['missing_ack','wrong_request','wrong_epoch','not_applied'])
def test_failed_new_sync_never_proves_automatic_readiness(rig,fault):
    g,node,adapter,old=rig
    resolved_but_quarantined(rig)
    fresh=HeartbeatCommands(adapter,'host-1',clock=g.clock,sleep=g.clock.sleep)
    snapshot=adapter.snapshot
    before=len(node.messages)
    original=ChampTransport.snapshot(adapter)
    def bad_ack():
        state,receipt=snapshot()
        if node.messages and node.messages[-1]['operation']==0 and node.messages[-1]['bridge_epoch']==fresh.epoch:
            if fault=='missing_ack':return original
            if fault=='wrong_request':state['last_request_issued_ns']+=1
            if fault=='wrong_epoch':state['bridge_epoch']='wrong'
            if fault=='not_applied':state['gait_zero']=False
        return state,receipt
    adapter.snapshot=bad_ack
    assert fresh._synchronize()==(False,'synchronization_refused_or_timeout')
    assert old.latched
    assert all(p['operation']==0 for p in node.messages[before:])
    assert len(node.messages[before:])==1 # No retry or automatic START.
    # Actual existing gap: a constructor's false latch is NOT native recovery.
    # No automatic integration is installed; externally this remains NO-GO.
    assert not fresh.latched


def test_unchanged_original_ack_reproduces_false_quarantine(rig,record_property):
    import ast,json,subprocess
    import champ_heartbeat as module
    original=subprocess.check_output(['git','show',
        'e9c9b8e0f79ab48282442887b43dae5ed48f7c03:champ_heartbeat.py'],text=True)
    tree=ast.parse(original)
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='HeartbeatCommands')
    method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='_ack')
    namespace=dict(vars(module))
    exec(compile(ast.Module(body=[method],type_ignores=[]),'<original-e9c9b8e-ACK>','exec'),namespace)
    g,node,adapter,manager=rig
    manager._ack=namespace['_ack'].__get__(manager)
    for _ in range(31):assert manager.execute(.15,0.,0.,.05)['completed_progress_credit']
    pending=callback_between_status_and_ack(rig)
    result=manager.execute(.15,0.,0.,.1035267087806378)
    assert pending==['staged','delivered']
    assert result['generation']==32 and result['state']=='uncertain'
    assert result['reason']=='controller_command_owner_changed' and manager.latched
    assert result['controller_acceptance']['last_request_generation']==32
    assert result['stop_certificate']['generation']==32 and result['controller_gait_zero']
    assert not result['completed_progress_credit']
    record_property('original_false_quarantine',json.dumps(result))
