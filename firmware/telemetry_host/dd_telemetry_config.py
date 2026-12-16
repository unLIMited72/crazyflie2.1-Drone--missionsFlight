"""Source-audited float transport. No control/parameter writes."""
from dataclasses import dataclass
SIZES = {'float': 4, 'uint32_t': 4, 'uint16_t': 2, 'int16_t': 2, 'uint8_t': 1, 'int8_t': 1}
@dataclass(frozen=True)
class Block:
    name: str
    period_ms: int
    variables: tuple

def fields(group, names, kind='float'):
    return tuple((f'{group}.{n}', kind) for n in names.split())
BLOCKS = (
    Block('A', 50, fields('stateEstimate', 'x y z vx vy vz')),
    Block('B', 50, fields('stateEstimate', 'qx qy qz qw')),
    Block('C', 50, fields('gyro', 'x y z') + fields('kalman', 'statePX statePY statePZ')),
    Block('D', 100, fields('motion', 'deltaX deltaY', 'int16_t') + fields('motion', 'squal outlierCount', 'uint8_t') + fields('ddHealth', 'flowHealth flowReadCnt flowRejectCnt flowProcCnt', 'uint32_t')),
    Block('E', 100, fields('range', 'zrange', 'uint16_t') + fields('ddHealth', 'tofHealth tofProcCnt', 'uint32_t')),
    Block('F', 100, fields('kalman', 'varX varY varZ') + fields('ddHealth', 'ekfBounds estimator', 'uint8_t') + fields('ddHealth', 'ekfResetCnt', 'uint32_t')),
    Block('G', 200, fields('pm', 'vbat') + fields('pm', 'batteryLevel', 'uint8_t') + fields('pm', 'state', 'int8_t') + fields('supervisor', 'info', 'uint16_t') + fields('ddSafety', 'flags', 'uint8_t')),
    Block('H', 200, fields('ddHealth', 'uptimeMs', 'uint32_t') + fields('estimator', 'rtApnd rtRej')),
)

# Optional A4 diagnostics. Default receiver still requests exactly A-H.
A4_BLOCKS = (
    Block('I', 50, fields('tofSurface', 'raw corrected innovation corrInnov inferredH')),
    Block('J', 100, fields('tofSurface', 'accepted updated surface candidate run', 'uint8_t')
          + fields('tofSurface', 'events', 'uint16_t') + fields('tofSurface', 'resets', 'uint32_t')),
    Block('K', 100, fields('ddFlowGuard', 'mode proposed reason recoverCnt', 'uint8_t')
          + fields('ddFlowGuard', 'isolatedMs updateAgeMs lastUpdateMs atIsoLastMs', 'uint32_t')),
    Block('L', 200, fields('tofSurface', 'rejects switches badCfg', 'uint32_t')
          + fields('ddFlowGuard', 'rejectCnt updateCnt atIsoCnt', 'uint32_t')),
)

FINAL_BLOCKS = (
    Block('M', 100, fields('ddReady', 'flags', 'uint16_t')
          + fields('ddReady', 'ekfGen', 'uint32_t') + fields('ddReady', 'relHeight')
          + fields('ddReady', 'bootCount', 'uint32_t') + fields('ddReady', 'groundAge', 'uint16_t')
          + fields('ddReady', 'blocked', 'uint8_t')),
    Block('N', 200, fields('ddReady', 'velVar minHeight hyst') + fields('ddReady', 'policy', 'uint8_t')),
)

def select_blocks(toc_types, a4_diagnostics=False, flight_readiness=False):
    """Missing fields are unavailable, type mismatches fail closed."""
    selected, missing = [], []
    for b in BLOCKS + (A4_BLOCKS if a4_diagnostics or flight_readiness else ()) + (FINAL_BLOCKS if flight_readiness else ()):
        variables = []
        for name, kind in b.variables:
            if name not in toc_types:
                missing.append(name)
            elif toc_types[name] != kind:
                raise ValueError(f'{name}: expected {kind}, got {toc_types[name]}')
            else:
                variables.append((name, kind))
        if variables:
            assert sum(SIZES[t] for _, t in variables) <= 26
            selected.append(Block(b.name, b.period_ms, tuple(variables)))
    return selected, missing
