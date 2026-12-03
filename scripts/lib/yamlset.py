"""Edita chaves simples do sim.yaml preservando comentarios: yamlset.py secao.chave=valor ...
Suporta 2 niveis (secao: / '  chave:') e 3 niveis (secao: / '  sub:' / '    chave:').
"""
import re
import sys
from pathlib import Path

p = Path(__file__).resolve().parents[2] / "config" / "sim.yaml"
s = p.read_text(encoding="utf-8")
for arg in sys.argv[1:]:
    path, val = arg.split("=", 1)
    parts = path.split(".")
    # localiza inicio da secao de nivel 0
    m = re.search(rf"^{re.escape(parts[0])}:\s*$", s, re.M)
    assert m, f"secao {parts[0]} nao encontrada"
    start = m.end()
    nxt = re.search(r"^[A-Za-z_]+:\s*$", s[start:], re.M)
    end = start + nxt.start() if nxt else len(s)
    blk = s[start:end]
    if len(parts) == 2:
        pat = rf"^(  {re.escape(parts[1])}:)[ \t]*[^\n#]*"
    else:
        m2 = re.search(rf"^  {re.escape(parts[1])}:\s*$", blk, re.M)
        assert m2, f"sub {parts[1]} nao encontrada"
        sub_start = m2.end()
        nxt2 = re.search(r"^  [A-Za-z_]+:\s*$", blk[sub_start:], re.M)
        sub_end = sub_start + nxt2.start() if nxt2 else len(blk)
        sub = blk[sub_start:sub_end]
        pat = rf"^(    {re.escape(parts[2])}:)[ \t]*[^\n#]*"
        new_sub, n = re.subn(pat, rf"\1 {val}", sub, count=1, flags=re.M)
        assert n == 1, f"chave {path} nao encontrada"
        blk = blk[:sub_start] + new_sub + blk[sub_end:]
        s = s[:start] + blk + s[end:]
        print(f"{path} = {val}")
        continue
    new_blk, n = re.subn(pat, rf"\1 {val}", blk, count=1, flags=re.M)
    assert n == 1, f"chave {path} nao encontrada"
    s = s[:start] + new_blk + s[end:]
    print(f"{path} = {val}")
p.write_text(s, encoding="utf-8")
