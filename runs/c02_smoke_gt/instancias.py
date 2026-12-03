"""Liga/desliga `profiles.c02.sensors.camera.instances.enabled` no sim.yaml (so essa linha): instancias.py on|off"""
import re, sys
from pathlib import Path
p = Path(__file__).resolve().parents[2] / "config" / "sim.yaml"
s = p.read_bytes().decode("utf-8")
novo = "true" if sys.argv[1] == "on" else "false"
pat = r"(    sensors:\r?\n      camera:\r?\n        instances:\r?\n          enabled: )(true|false)"
s2, n = re.subn(pat, rf"\g<1>{novo}", s, count=1)
assert n == 1
p.write_bytes(s2.encode("utf-8"))
print("instances.enabled =", novo)
