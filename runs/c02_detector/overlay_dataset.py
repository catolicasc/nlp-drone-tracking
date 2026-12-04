"""Overlay de conferencia do conjunto (#113): desenha as caixas do indice (vermelho = vitima, verde = pedestre, cinza = ignorar) em N quadros espacados.
Uso: overlay_dataset.py <pasta do conjunto> <saida_dir> [N=4] [prefixo]"""
import json, sys
from pathlib import Path
import cv2
pasta, saida = Path(sys.argv[1]), Path(sys.argv[2]); n = int(sys.argv[3]) if len(sys.argv) > 3 else 4
pref = sys.argv[4] if len(sys.argv) > 4 else "ov"
q = [json.loads(l) for l in (pasta / "indice.jsonl").read_text().splitlines()]
q = [x for x in q if any(i["classe"] == "vitima" and i["rotulo"] for i in x["instancias"])]
saida.mkdir(parents=True, exist_ok=True)
for k in range(n):
    x = q[int((k + 0.5) * len(q) / n)]
    im = cv2.imread(str(pasta / x["arquivo"]))
    for i in x["instancias"]:
        c = (128, 128, 128) if not i["rotulo"] else ((0, 0, 255) if i["classe"] == "vitima" else (0, 200, 0))
        x0, y0, x1, y1 = map(int, i["caixa"]); cv2.rectangle(im, (x0, y0), (x1, y1), c, 1)
        cv2.putText(im, f'{i["classe"][0]} {i["dist_camera_m"]}', (x0, max(10, y0 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, c, 1)
    cv2.imwrite(str(saida / f"{pref}_{k}.jpg"), im, [cv2.IMWRITE_JPEG_QUALITY, 85])
print("ok", n)
