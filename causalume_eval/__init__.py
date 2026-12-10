"""Causalume Eval: executable, expert-grounded failure scenarios for warehouse autonomy.

A scenario file describes a real-world failure mechanism (where it comes from, the
first warning cue, how it unfolds), the world it happens in, the parameters to vary
and machine-readable assertions. Teams run the scenario in their own simulator, export
a trajectory log, and the evaluator scores it. A small reference simulator is included
so the whole pipeline can be tried without any simulator installed.
"""

__version__ = "0.1.0"
SCHEMA_VERSION = "0.1"
