"""Action-specific permissions, unchanged native owner and expiry; fake transport."""
import pytest
from test_champ_heartbeat import gate, rig
from champ_heartbeat import START

ALIGN='find_marvin_apriltag_alignment_supervised'
SEARCH='find_marvin_apriltag_search_supervised'
DEMO='find_marvin_apriltag_supervised'


@pytest.mark.parametrize('yaw', [.4,-.4])
def test_explicit_alignment_completes_at_040(rig,yaw):
    g,node,_,m=rig
    result=m.execute(0.,0.,yaw,.5,motion_context=ALIGN)
    assert result['ok'] and result['completed_progress_credit'] and result['controller_gait_zero']
    assert sum(p['operation']==START for p in node.messages)==1
    assert g.last['gait_zero'] and not g.last['active']


@pytest.mark.parametrize('context,axes,duration', [
    (DEMO,(0.,0.,.4),.5),(SEARCH,(0.,0.,.4),.5),(ALIGN,(0.,0.,.8),.5),
    (ALIGN,(0.,0.,.6),.5),(ALIGN,(0.,0.,-.6),.5),
    (ALIGN,(0.,0.,.25),.5),(ALIGN,(.15,0.,0.),.5),(ALIGN,(0.,.08,0.),.5),
    (ALIGN,(0.,0.,.4),.501),('TURN',(0.,0.,.4),.5),
    (ALIGN,(0.,0.,.4001),.5),(ALIGN,(.01,0.,.4),.5),
])
def test_rejects_cross_action_speed_and_axes_without_native_start(rig,context,axes,duration):
    _,node,_,m=rig
    result=m.execute(*axes,duration,motion_context=context)
    assert not result['ok'] and result['state']=='refused' and not node.messages


def test_unmarked_rotation_retains_existing_collision_protection(rig):
    _,node,_,m=rig
    m.lidar_reader=m.lidar_admission_reader=lambda:dict(available=False)
    assert not m.execute(0.,0.,.4,.5)['ok']
    assert not any(p['operation']==START for p in node.messages)


def test_unresolved_ownership_refuses_alignment(rig):
    _,node,_,m=rig
    m.latched=True
    assert m.execute(0.,0.,.4,.5,motion_context=ALIGN)['reason']=='owner_busy_or_unresolved'
    assert not node.messages
