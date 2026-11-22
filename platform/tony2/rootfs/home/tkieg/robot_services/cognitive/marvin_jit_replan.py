"""Bounded advisory replanning after a certified, stopped zero-transport veto.

The runtime validates ownership, STOP, Bridge/interlock and the negative
transport certificate first. This module grants observation work only; neither
its selection nor its LiDAR snapshot is motion authority.
"""
import copy

from marvin_blocked_wait import material_route_change
from marvin_local_obstacle_avoidance import MAX_LOCAL_AVOIDANCE_ACTIONS, select_marvin_escape_action
from marvin_route_obstruction import evaluate_route_progress

# A second bound on observation work, independent of the physical-action cap.
MAX_JIT_REPLANS_PER_MISSION = MAX_LOCAL_AVOIDANCE_ACTIONS


def jit_replan_candidate(veto, *, expected_session, previous_selection,
                         vetoed_action_type, remaining_avoidance_actions,
                         allow_strafe, history):
    """Use the ordinary shared selector; never force or retry a primitive.

    A new sequence/frame alone does not create another credit. Subsequent
    vetoes need newer same-session LiDAR with material *improvement* relative
    to the last admitted epoch. Alignment and scan noise cannot reset credit.
    """
    snapshot, association = veto['snapshot'], veto['association']
    selected = select_marvin_escape_action(snapshot, association,
        expected_session=expected_session, allow_strafe=allow_strafe,
        previous_selection=previous_selection,
        remaining_avoidance_actions=remaining_avoidance_actions)
    kind = selected.get('action_type')
    option = selected.get('options', {}).get(kind, {})
    result = dict(eligible=False, reason='no_safe_alternative',
        vetoed_action_type=vetoed_action_type, alternative_action_type=kind,
        producer_session=expected_session,
        acquisition_sequence=snapshot.get('acquisition_sequence'),
        route=copy.deepcopy(selected.get('route')), selection=selected,
        motion_authority=False)
    if (kind is None or kind == vetoed_action_type
            or option.get('permitted') is not True
            or option.get('hard_safety_permitted') is not True
            or option.get('improves_route') is not True):
        return result
    if len(history) >= MAX_JIT_REPLANS_PER_MISSION:
        return dict(result, reason='jit_replan_limit_reached')
    if history:
        old = history[-1]
        sequence, previous_sequence = result['acquisition_sequence'], old['acquisition_sequence']
        if (old['producer_session'] != expected_session
                or type(sequence) is not int or type(previous_sequence) is not int
                or sequence <= previous_sequence
                or not material_route_change(old['route'], result['route'])
                or evaluate_route_progress(old['route'], result['route'])['meaningful_progress'] is not True):
            return dict(result, reason='equivalent_jit_veto_epoch')
    return dict(result, eligible=True, reason='fresh_alternative_requires_new_observation')
