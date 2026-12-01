"""Safety decisions from explicitly selected control-critical validators.

No dependence on the observation-only /system/health topic. Warnings from
that topic never change this policy's fault generation or motion permission.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class SafetyDecision:
    reasons: tuple
    fault_generation: int

    @property
    def permitted(self):
        return not self.reasons


class SafetyPolicy:
    def __init__(self, gates):
        self.gates = tuple(gates)
        if not self.gates:
            raise ValueError('At least one safety gate is required')
        self.generation = 0
        self.was_permitted = True

    def evaluate(self):
        reasons = tuple(reason for gate in self.gates for reason in gate.failure_reasons())
        permitted = not reasons
        if self.was_permitted and not permitted:
            self.generation += 1
        self.was_permitted = permitted
        return SafetyDecision(reasons, self.generation)
