"""Taxa sim/parede em INTERVALO a partir das linhas `[rate]` do log do Isaac (acumuladas): (sim_b - sim_a) / (parede_b - parede_a).
Uso: taxa_intervalo.py <log> <parede_ini_s> <parede_fim_s>   (usa as linhas [rate] mais proximas dos limites)"""
import re, sys
log, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
rows = []
for ln in open(log, encoding="utf-8", errors="replace"):
    m = re.search(r"\[rate\] sim=([\d.]+)s parede=([\d.]+)s .*razao_fis=([\d.]+)x", ln)
    if m:
        rows.append((float(m.group(2)), float(m.group(1))))
rows.sort()
ini = min(rows, key=lambda r: abs(r[0] - a)); fim = min(rows, key=lambda r: abs(r[0] - b))
if fim[0] <= ini[0]:
    print("intervalo vazio"); sys.exit(1)
print(f"{(fim[1]-ini[1])/(fim[0]-ini[0]):.3f}x  (sim {ini[1]:.1f}->{fim[1]:.1f} s, parede {ini[0]:.1f}->{fim[0]:.1f} s)")
