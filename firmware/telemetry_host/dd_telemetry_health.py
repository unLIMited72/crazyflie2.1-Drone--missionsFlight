import math

def normalize(q):
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ValueError('invalid quaternion')
    norm = math.sqrt(sum(v*v for v in q))
    if not 0.5 <= norm <= 1.5:
        raise ValueError('quaternion norm outside [0.5, 1.5]')
    return tuple(v/norm for v in q)

def world_to_body(v, q):
    if len(v) != 3 or not all(math.isfinite(a) for a in v):
        raise ValueError('invalid velocity')
    x,y,z,w = normalize(q)
    # R maps body to local world in kalmanCoreExternalizeState. Invert with R^T.
    r = ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
         (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
         (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))
    return tuple(sum(r[j][i]*v[j] for j in range(3)) for i in range(3))

def counter_delta(new, old, bits=32):
    return (new-old) & ((1 << bits)-1)

def sensor_health(word, host_age_ms, stale_ms=300):
    if word is None:
        return {'state': 'UNAVAILABLE', 'valid': None, 'age_ms': None, 'status': None}
    age = word & 65535
    seen, valid, error = bool(word & (1<<25)), bool(word & (1<<24)), bool(word & (1<<26))
    state = 'UNKNOWN' if not seen else 'VALID'
    if error or ((seen or word & (1<<27)) and not valid): state = 'INVALID'
    if host_age_ms > stale_ms or (seen and age + host_age_ms > stale_ms): state = 'STALE'
    return {'state': state, 'valid': valid if seen or error or word & (1<<27) else None,
            'age_ms': age, 'effective_age_ms': age + host_age_ms,
            'status': (word >> 16) & 255, 'api_error': error}

SUPERVISOR = ('can_arm','armed','auto_arming','can_fly','flying','tumbled',
              'locked','crashed','high_level_active','trajectory_finished',
              'high_level_disabled','deck_fault')
def supervisor_flags(value):
    return None if value is None else {name: bool(value & (1<<i)) for i,name in enumerate(SUPERVISOR)}
