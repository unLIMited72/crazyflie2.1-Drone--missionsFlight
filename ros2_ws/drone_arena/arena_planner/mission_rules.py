"""Explicit R3 boundary policy, shared by the editor and offline planner."""
import copy

R3_GATE = 'opaque_partition_provisional'

def is_m1_exit(o):
    return o.get('mission_transition') == 'M1_M2' or o.get('id') == R3_GATE

def mission_sequence(d):
    sequence = copy.deepcopy(d['sequence'])
    exits = [o for o in d['objects'] if is_m1_exit(o)]
    # A marker-free M1 still crosses its explicitly configured opening before M2.
    # Empty legacy facility maps remain empty drafts.
    if not any(s['mission'] in ('M1','M2') for s in sequence):
        return sequence
    if len(exits) > 1:
        from .model import PlanningError
        raise PlanningError('Multiple M1_M2 gates: select one mission_transition')
    if not exits:
        return sequence
    name = exits[0]['id']
    sequence = [s for s in sequence if s['object'] != name]
    index = next((i for i, s in enumerate(sequence) if s['mission'] != 'M1'), len(sequence))
    sequence.insert(index, {'mission': 'M1', 'object': name})
    return sequence

def upgrade_r3(d):
    """Migrate saved R3 maps; preserve location, orientation and explicit margins."""
    for o in d['objects']:
        if is_m1_exit(o):
            o['mission_transition'] = 'M1_M2'
            aperture = o['opening'] if o.get('opening') else o
            aperture['width'] = .5
            aperture.setdefault('height', .5)
            o.setdefault('passage_radius', .2)
    d['sequence'] = mission_sequence(d)
