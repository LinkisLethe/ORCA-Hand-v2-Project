"""Shared high-resolution monotonic clock for STS feedback and load protection.

Use this clock for both sample stamps and freshness checks. Windows Python
before 3.13 uses a coarse tick counter for time.monotonic().
"""
from time import perf_counter as monotonic
