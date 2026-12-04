"""Resumo das avaliacoes (#113): le resultados/*.json e escreve resultados/resumo.md (uma linha por configuracao e conf).
Uso: python resumo_resultados.py [pasta_resultados]"""
import json, sys
from pathlib import Path
pasta = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent / "resultados"
linhas = ["| config | pesos (sha256 8) | imgsz | tiling | conf | recall vitima (k/n) | IC95 | recall pedestre | precisao | FP/quadro | recall vit. 0-12 m | 12-20 m | 20-35 m | >=35 m | ms GPU | ms CPU |",
          "| --- | --- | ---: | --- | ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
def pct(t): return "-" if t is None else f"{100 * t:.1f} %"
for f in sorted(pasta.glob("*.json")):
    if f.name.endswith(".deteccoes.json") or f.name == "resumo.json":
        continue
    d = json.loads(f.read_text(encoding="utf-8")); c = d["config_detector"]
    tl = c["tiling"]; tl = "-" if not tl else f'{tl["linhas"]}x{tl["colunas"]}@{tl["sobreposicao"]}'
    for conf, m in d["metricas_por_conf"].items():
        rv = m["recall_vitima"]; fx = m["recall_vitima_por_faixa"]
        g = lambda k: pct(fx[k]["taxa"]) + f' ({fx[k]["n"]})' if k in fx else "-"
        cpu = d["tempo_cpu"]["mediana_ms"] if d.get("tempo_cpu") else "-"
        linhas.append(f'| {d["nome"]} | {c["pesos"]} ({(c["sha256"] or "")[:8]}) | {c["imgsz"]} | {tl} | {conf} | {rv["k"]}/{rv["n"]} = {pct(rv["taxa"])} | [{pct(rv["ic95"][0])}; {pct(rv["ic95"][1])}] | '
                      f'{pct(m["recall_pedestre"]["taxa"])} | {pct(m["precisao"]["taxa"])} | {m["fp_por_quadro"]} | {g("0-12 m")} | {g("12-20 m")} | {g("20-35 m")} | {g(">=35 m")} | {d["tempo_dispositivo"]["mediana_ms"]} | {cpu} |')
(pasta / "resumo.md").write_text("\n".join(linhas) + "\n", encoding="utf-8"); print("\n".join(linhas))
