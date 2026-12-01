"""Independent permission decisions; diagnostic warnings do not latch faults."""
from dataclasses import dataclass


@dataclass(frozen=True)
class GateAssessment:
    reasons: tuple
    warnings: tuple = ()


@dataclass(frozen=True)
class SafetyDecision:
    reasons: tuple
    fault_generation: int
    warnings: tuple = ()

    @property
    def permitted(self):
        return not self.reasons

    @property
    def state(self):
        return 'unsafe' if self.reasons else 'degraded' if self.warnings else 'normal'


class SafetyPolicy:
    def __init__(self, gates):
        self.gates = tuple(gates)
        if not self.gates:
            raise ValueError('At least one safety gate is required')
        self.generation = 0
        self.was_permitted = True

    def evaluate(self):
        assessments = [gate.assess() if callable(getattr(gate, 'assess', None))
                       else GateAssessment(tuple(gate.failure_reasons())) for gate in self.gates]
        reasons = tuple(reason for item in assessments for reason in item.reasons)
        warnings = tuple(warning for item in assessments for warning in item.warnings)
        permitted = not reasons
        if self.was_permitted and not permitted:
            self.generation += 1
        self.was_permitted = permitted
        return SafetyDecision(reasons, self.generation, warnings)
