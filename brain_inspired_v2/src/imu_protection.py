"""Protective EMA is separate from the unchanged old-B EMA state."""
from dataclasses import dataclass
import math
@dataclass(frozen=True)
class ProtectionConfig:
    ema_beta:float=.25
    maximum_correction:float=.25
    clear_correction:float=.0001
    minimum_weight:float=.1
    maximum_weight:float=.9
    def __post_init__(self):
        if (self.ema_beta,self.maximum_correction,self.clear_correction,self.minimum_weight,self.maximum_weight)!=(.25,.25,.0001,.1,.9):raise ValueError('V2 final protection parameters frozen')
class ProtectiveEMA:
    def __init__(self,cfg=ProtectionConfig()):self.cfg=cfg;self.correction=0.
    def update(self,gate):
        target=self.cfg.maximum_correction if gate else 0.
        self.correction+=self.cfg.ema_beta*(target-self.correction)
        if not gate and self.correction<=self.cfg.clear_correction:self.correction=0.
        if not math.isfinite(self.correction) or not 0<=self.correction<=self.cfg.maximum_correction:raise ValueError('Invalid protection EMA')
        return self.correction
