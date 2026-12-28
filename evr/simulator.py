"""Runs the C++ simulator (build/sim, or the program named by the variable EVR_SIM)."""
import json
import os
import resource
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM = os.environ.get("EVR_SIM", os.path.join(ROOT, "build", "sim"))
METHODS = ("pibt", "evr-pibt", "evr-pibt-several")     # the last one is not used in the paper


def _stack():                                          # PIBT recurses once per pushed agent
    hard = resource.getrlimit(resource.RLIMIT_STACK)[1]
    resource.setrlimit(resource.RLIMIT_STACK, (hard, hard))


def run(method, agents, seed, steps, graph=None, grid=None, instance=None, dist_mb=None, trace=None):
    """graph or grid: file; instance: file with starts and goals (else drawn from the seed). Returns the result dict."""
    cmd = [SIM, "--method", method, "--agents", agents, "--seed", seed, "--steps", steps]
    for k, v in (("--graph", graph), ("--map", grid), ("--instance", instance), ("--dist-mb", dist_mb), ("--trace", trace)):
        if v is not None:
            cmd += [k, v]
    p = subprocess.run(list(map(str, cmd)), capture_output=True, text=True, preexec_fn=_stack)
    if p.returncode:
        raise RuntimeError(f"simulator stopped with code {p.returncode}: {p.stderr[-300:]}")
    r = json.loads(p.stdout)
    r["longest_wait"] = max(r["max_wait_done"], r["max_open_wait"])
    r["check_failures"] = sum(v for part in ("rule_use_total", "probe", "lower_use") for k, v in r[part].items() if "FAILED" in k)
    return r
