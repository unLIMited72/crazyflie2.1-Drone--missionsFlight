"""Compatibility imports for older test tools; active M1 lives in m1_runtime."""
from .m1_runtime import M1Runtime as TrialRuntime
from .m1_guidance import M1Guidance as MarkerApproach
from .landing_evidence import LandingEvidence

__all__ = ["TrialRuntime", "MarkerApproach", "LandingEvidence"]
