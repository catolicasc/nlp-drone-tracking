#!/usr/bin/env python3
"""Gera os terrenos de apps/isaac_app/standalone/assets/terrains/ no Blender.

Terreno = grid 80 m x 80 m (0,5 m/vertice) com relevo procedural
(mathutils.noise.hetero_terrain), centro plano (pad de decolagem, raio
`flat_r`) e bordas voltando a z=0,05 m para encontrar o DefaultGroundPlane do
Isaac. Textura PBR CC0 da Poly Haven (Diffuse/Normal/Roughness) baixada pela
API publica; material Principled -> UsdPreviewSurface no export.

Uso (Windows, Blender 5.x):
  "C:/Program Files/Blender Foundation/Blender 5.3/blender.exe" -b --python scripts/blender/gen_terrenos.py
  depois: python apps/isaac_app/standalone/assets/terrains/make_ira_env.py

Opcoes por variavel de ambiente:
  TERRENOS="terreno_campo_seco"   gera so os nomes listados (separados por virgula)
  TERRENOS_RES=4k|2k|1k           resolucao das texturas (default: a de cada terreno)
Tambem pode ser executado dentro de um Blender aberto (via MCP/console): as
funcoes ficam em bpy.app.driver_namespace["terrenos"].
"""
from __future__ import annotations

import json
import math
import os
import urllib.request
from pathlib import Path

import bpy
from mathutils import Vector, noise

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "apps" / "isaac_app" / "standalone" / "assets" / "terrains"
SIZE_M = 80.0
RES = 160  # subdivisoes -> 0,5 m

# nome -> parametros do relevo + textura Poly Haven (id, tamanho real em m, resolucao)
TERRENOS: dict[str, dict] = {
    "terreno_campo_ondulado": dict(relief=2.5, flat_r=8.0, scale=18.0, octaves=5, seed=1,
                                   tex="rocky_terrain_02", tex_size_m=90.0, tex_res="4k"),
    "terreno_colinas_rochosas": dict(relief=4.0, flat_r=8.0, scale=14.0, octaves=6, seed=7,
                                     tex="rocky_terrain_03", tex_size_m=90.0, tex_res="4k"),
    "terreno_campo_seco": dict(relief=0.6, flat_r=4.0, scale=9.0, octaves=4, seed=13,
                               tex="dry_ground_rocks", tex_size_m=4.0, tex_res="2k"),
}
UA = "nlp-drone-tracking-terrenos/1.0 (+https://github.com/catolicasc/nlp-drone-tracking)"
MAPS = {"Diffuse": "Base Color", "nor_gl": "Normal", "Rough": "Roughness"}


def make_terrain(name: str, relief: float, flat_r: float, scale: float, octaves: int, seed: int,
                 uv_tiles: float, size: float = SIZE_M, res: int = RES, base: float = 0.05, **_):
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=res, y_subdivisions=res, size=size)
    ob = bpy.context.active_object
    ob.name = name
    ob.data.name = name
    half = size / 2.0
    off = Vector((seed * 37.1, seed * 11.7, seed * 5.3))
    for v in ob.data.vertices:
        x, y = v.co.x, v.co.y
        r = math.hypot(x, y)
        m_in = min(1.0, max(0.0, (r - flat_r) / 10.0))  # 0 no centro -> 1 a flat_r+10 m
        edge = min(half - abs(x), half - abs(y))
        m_out = min(1.0, max(0.0, edge / 10.0))  # 1 dentro -> 0 na borda
        n = noise.hetero_terrain(Vector((x, y, 0)) / scale + off, 1.0, 2.0, octaves, 0.3)
        v.co.z = base + relief * m_in * m_out * min(1.0, max(0.0, n * 0.5))
    uv = ob.data.uv_layers.active
    for loop in uv.data:
        loop.uv = (loop.uv[0] * uv_tiles, loop.uv[1] * uv_tiles)
    ob.data.shade_smooth()
    ob.data.update()
    zs = [v.co.z for v in ob.data.vertices]
    print(f"[terrenos] {name}: {len(zs)} vertices, z {min(zs):.2f}..{max(zs):.2f} m")
    return ob


def download_polyhaven(tex_id: str, res: str, dest: Path) -> dict[str, Path]:
    """Baixa Diffuse/nor_gl/Rough (jpg) de https://polyhaven.com/a/<id> (CC0)."""
    dest.mkdir(parents=True, exist_ok=True)
    # A API da Poly Haven recusa (403) requests sem User-Agent.
    def _get(url: str):
        return urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": UA}), timeout=120)

    with _get(f"https://api.polyhaven.com/files/{tex_id}") as r:
        files = json.load(r)
    out = {}
    for key in MAPS:
        entry = files.get(key, {}).get(res, {}).get("jpg")
        if not entry:
            raise RuntimeError(f"{tex_id}: mapa {key} {res} jpg indisponivel")
        p = dest / f"{tex_id}_{key}_{res}.jpg"
        if not p.exists() or p.stat().st_size != entry.get("size", -1):
            print(f"[terrenos] baixando {p.name} ({entry.get('size', 0) // 1024} KiB)")
            with _get(entry["url"]) as r, open(p, "wb") as f:
                f.write(r.read())
        out[key] = p
    return out


def make_material(name: str, maps: dict[str, Path]) -> bpy.types.Material:
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    uvn = nt.nodes.new("ShaderNodeUVMap")
    for key, sock in MAPS.items():
        tex = nt.nodes.new("ShaderNodeTexImage")
        tex.image = bpy.data.images.load(str(maps[key]), check_existing=True)
        tex.image.colorspace_settings.name = "sRGB" if key == "Diffuse" else "Non-Color"
        nt.links.new(uvn.outputs["UV"], tex.inputs["Vector"])
        if key == "nor_gl":
            nm = nt.nodes.new("ShaderNodeNormalMap")
            nt.links.new(tex.outputs["Color"], nm.inputs["Color"])
            nt.links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])
        else:
            nt.links.new(tex.outputs["Color"], bsdf.inputs[sock])
    return mat


def export_usd(ob: bpy.types.Object, out_dir: Path) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    for o in bpy.data.objects:
        o.hide_set(False)
        o.hide_render = False
        o.select_set(o is ob)
    bpy.context.view_layer.objects.active = ob
    fp = out_dir / f"{ob.name}.usd"
    bpy.ops.wm.usd_export(
        filepath=str(fp), selected_objects_only=True, export_materials=True,
        generate_preview_surface=True, export_textures_mode="NEW", overwrite_textures=True,
        relative_paths=True, export_normals=True, export_uvmaps=True, export_lights=False,
        export_cameras=False, root_prim_path="/" + ob.name, convert_orientation=False,
    )
    print(f"[terrenos] exportado {fp} ({fp.stat().st_size // 1024} KiB)")
    return fp


def build(name: str, cache: Path) -> Path:
    p = TERRENOS[name]
    res = os.getenv("TERRENOS_RES") or p["tex_res"]
    ob = make_terrain(name, uv_tiles=SIZE_M / p["tex_size_m"], **p)
    maps = download_polyhaven(p["tex"], res, cache / p["tex"])
    ob.data.materials.append(make_material(f"{p['tex']}_{name}", maps))
    return export_usd(ob, OUT / name)


def main() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    names = [n for n in os.getenv("TERRENOS", ",".join(TERRENOS)).split(",") if n.strip()]
    cache = Path(os.getenv("TERRENOS_CACHE", str(Path.home() / ".cache" / "polyhaven")))
    for n in names:
        build(n.strip(), cache)
    print("[terrenos] concluido; agora rode assets/terrains/make_ira_env.py")


bpy.app.driver_namespace["terrenos"] = {"make_terrain": make_terrain, "build": build, "TERRENOS": TERRENOS}

if __name__ == "__main__" and bpy.app.background:
    main()
