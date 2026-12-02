#!/usr/bin/env python3
"""Monta o cenario completo de deslizamento (Blender 5.x headless) e exporta USD.

Cenario `cenario_deslizamento` (160 m em X por 120 m em Y, Z-up, metros, drone
na origem olhando +X):

  - clareira plana (raio 14 m) no centro: pad de decolagem e area das pessoas IRA;
  - encosta a +X: o terreno base sobe de 0 m (x=4) a ~20 m (x>=48) seguindo o
    perfil lateral do bloco Meshy `terreno_deslizamento` (x 8..61, y +-20),
    de modo que o bloco fica encaixado na encosta; planalto ate x~85 e depois
    desce ate a borda (fica atras da crista, invisivel do drone a <=10 m);
  - leque de lama em frente ao pe do bloco e estrada de terra ao sul (y=-38)
    recebem material de lama (Poly Haven brown_mud_rocks_01); o resto grama/rocha
    aerea (aerial_grass_rock);
  - campo ondulado a -X, colina suave a +Y, mata (arvores Meshy) ao sul;
  - props Meshy (casa colapsada, pickup tombada, entulho) em meshy_output/,
    apoiados no terreno por raycast; faltando o GLB o prop e pulado com aviso.

Uso:
  "C:/Program Files/Blender Foundation/Blender 5.3/blender.exe" -b --python scripts/blender/gen_cenario.py
  depois: python apps/isaac_app/standalone/assets/terrains/make_ira_env.py

Variaveis: CENARIO_RES=4k|2k (texturas), CENARIO_SEM_PROPS=1 (so o terreno),
TERRENOS_CACHE (cache Poly Haven, default ~/.cache/polyhaven).
Reaproveita download_polyhaven/make_material de gen_terrenos.py.
"""
from __future__ import annotations

import math
import os
import random
import sys
from pathlib import Path

import bpy
from mathutils import Vector, noise

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from gen_terrenos import download_polyhaven, make_material  # noqa: E402

ROOT = HERE.parents[1]
NAME = "cenario_deslizamento"
OUT = ROOT / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / NAME
BLOCK_USD = ROOT / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / "terreno_deslizamento" / "terreno_deslizamento.usd"
MESHY = ROOT / "meshy_output"

X0, X1, Y0, Y1 = -60.0, 100.0, -60.0, 60.0
STEP = 0.5
BASE_Z = 0.05
CLEAR_R = 14.0          # clareira plana
ROAD_Y, ROAD_W = -38.0, 6.0

# Perfil da encosta (z em funcao de x) medido nas bordas laterais (y=+-18) do
# bloco Meshy; o bloco fica entre x=8 e 61 e seu planalto esta a ~20,4 m.
HILL = [(0, 0.0), (4, 0.0), (8, 1.6), (12, 3.7), (16, 4.7), (20, 7.0), (24, 8.3), (28, 10.1),
        (32, 12.4), (36, 17.0), (40, 19.5), (44, 20.0), (48, 20.4), (85, 20.4), (100, 0.0)]
BLOCK = dict(x0=8.05, x1=61.35, y0=-20.0, y1=20.0)
# Altura do topo das bordas do bloco (preenchido por block_edges() a partir
# da malha importada): "sul"/"norte" em funcao de x, "frente"/"fundo" em y.
EDGES: dict[str, list] = {}

TEX = {
    "grama": dict(id="aerial_grass_rock", size_m=15.0, res="4k"),
    "lama": dict(id="brown_mud_rocks_01", size_m=3.0, res="2k"),
}

# Props Meshy: pasta em meshy_output/<job>/ com um .glb; tamanho real (m) do
# maior lado e lista de (x, y, yaw_graus). `afundar` enterra a base (m).
PROPS = {
    "casa_colapsada": dict(size_m=9.0, afundar=0.6, faces=120000, at=[(14.0, -25.0, 20.0)]),
    "pickup_tombada": dict(size_m=5.2, afundar=0.3, faces=80000, at=[(4.0, 13.0, -35.0)]),
    "entulho": dict(size_m=7.0, afundar=0.4, faces=60000, at=[(10.0, -9.0, 0.0), (19.0, 7.0, 140.0), (-6.0, 24.0, 70.0)]),
    "arvore": dict(size_m=16.0, afundar=0.2, faces=15000, altura=True, at="mata"),
}


def interp(prof, x):
    if x <= prof[0][0]:
        return prof[0][1]
    for (xa, za), (xb, zb) in zip(prof, prof[1:]):
        if x <= xb:
            return za + (zb - za) * (x - xa) / (xb - xa)
    return prof[-1][1]


def smooth(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3 - 2 * t)


def in_block(x, y, pad=0.0):
    return BLOCK["x0"] - pad <= x <= BLOCK["x1"] + pad and BLOCK["y0"] - pad <= y <= BLOCK["y1"] + pad


def height(x, y):
    """Altura do terreno base em (x, y)."""
    r = math.hypot(x, y)
    hill = interp(HILL, x)
    # ruido suave (campo ondulado) e colina a +Y
    n1 = noise.hetero_terrain(Vector((x, y, 0)) / 22.0 + Vector((3.1, 7.7, 0)), 1.0, 2.0, 5, 0.35)
    rolling = 1.8 * max(0.0, n1 * 0.5)
    north = 4.0 * smooth((y - 25.0) / 35.0) * (0.6 + 0.4 * max(0.0, n1))
    # a encosta domina a +X; a oeste do pe o relevo e o campo
    w_hill = smooth((x - 2.0) / 10.0)
    z = hill * (1.0 + 0.04 * n1) * w_hill + (rolling + north) * (1.0 - 0.7 * w_hill)
    # clareira plana com rampa de 10 m
    z *= smooth((r - CLEAR_R) / 10.0)
    # leque de lama: deprime um pouco o chao em frente ao pe do bloco
    if -4.0 < x < BLOCK["x0"] and abs(y) < 26.0:
        z -= 0.3 * smooth((x + 4.0) / 6.0) * smooth((26.0 - abs(y)) / 6.0) * smooth((r - 10.0) / 6.0)
    # estrada: faixa plana rebaixada 10 cm
    d_road = abs(y - ROAD_Y)
    if d_road < ROAD_W:
        k = smooth(1.0 - d_road / ROAD_W)
        z = z * (1 - k) + (z - 0.1) * k if d_road > ROAD_W / 2 else z - 0.1
    # bordas -X/-Y/+Y voltam a 0 (encontram o chao plano do Isaac)
    edge = min(x - X0, Y1 - y, y - Y0)
    z *= smooth(edge / 12.0)
    # Encaixe do bloco Meshy: as paredes do bloco (y=+-20, x=8 e x=61) sao
    # verticais ate z=-5,2. Nas bordas o terreno base e levado exatamente a
    # altura do topo da parede (medida em block_edges) e as faces sob o bloco
    # sao removidas em make_base(), entao nem parede nem degrau aparecem.
    ay = abs(y)
    if EDGES:
        if BLOCK["x0"] - 0.6 <= x <= BLOCK["x1"] + 0.6 and 19.4 <= ay <= 28.0:
            w = smooth((28.0 - min(ay, 28.0)) / 8.0) if ay >= 20.0 else 1.0
            z = w * (interp(EDGES["sul" if y < 0 else "norte"], x) + 0.1) + (1 - w) * z
        if BLOCK["x1"] - 0.6 <= x <= BLOCK["x1"] + 10.0 and ay <= 19.4:
            w = smooth((BLOCK["x1"] + 10.0 - x) / 10.0) if x >= BLOCK["x1"] else 1.0
            z = w * (interp(EDGES["fundo"], y) + 0.1) + (1 - w) * z
        if 2.0 <= x <= BLOCK["x0"] + 0.6 and ay <= 19.4:
            w = smooth((x - 2.0) / 6.0) if x <= BLOCK["x0"] else 1.0
            z = w * (interp(EDGES["frente"], y) + 0.05) + (1 - w) * z
    return BASE_Z + z


def make_base():
    nx, ny = int(round((X1 - X0) / STEP)), int(round((Y1 - Y0) / STEP))
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=nx, y_subdivisions=ny, size=1.0)
    ob = bpy.context.active_object
    ob.name = ob.data.name = NAME
    ob.scale = (X1 - X0, Y1 - Y0, 1.0)
    ob.location = ((X0 + X1) / 2, (Y0 + Y1) / 2, 0.0)
    bpy.ops.object.transform_apply(location=True, scale=True, rotation=True)
    me = ob.data
    for v in me.vertices:
        v.co.z = height(v.co.x, v.co.y)
    # Uma camada UV por material, ja escalada pelo tamanho real da textura
    # (o exportador USD nao traduz o no Mapping, so UVMap -> Image Texture).
    for key, t in TEX.items():
        uv = me.uv_layers.new(name=f"uv_{key}")
        k = 1.0 / t["size_m"]
        for poly in me.polygons:
            for li in poly.loop_indices:
                co = me.vertices[me.loops[li].vertex_index].co
                uv.data[li].uv = (co.x * k, co.y * k)
    # materiais: 0 grama, 1 lama (leque + estrada)
    mats = {}
    cache = Path(os.getenv("TERRENOS_CACHE", str(Path.home() / ".cache" / "polyhaven")))
    for key, t in TEX.items():
        res = os.getenv("CENARIO_RES") or t["res"]
        maps = download_polyhaven(t["id"], res, cache / t["id"])
        mat = make_material(f"{t['id']}_{NAME}", maps)
        uvn = next(n for n in mat.node_tree.nodes if n.type == "UVMAP")
        uvn.uv_map = f"uv_{key}"
        me.materials.append(mat)
        mats[key] = len(me.materials) - 1
    for poly in me.polygons:
        c = poly.center
        fan = (-4.0 < c.x < 32.0 and abs(c.y) < 26.0) and not in_block(c.x, c.y, -0.5)
        road = abs(c.y - ROAD_Y) < ROAD_W / 2 and c.x < 45.0
        poly.material_index = mats["lama"] if (fan or road) else mats["grama"]
    # remove as faces sob o bloco (o bloco e fechado ate z=-5,2)
    import bmesh
    bm = bmesh.new()
    bm.from_mesh(me)
    # pad -0.2: centros a 0,25 m da parede ficam dentro -> a base termina
    # exatamente na parede (vertices em y=+-20, x=8 e x=61) na altura do topo.
    kill = [f for f in bm.faces if in_block(*f.calc_center_median().xy, -0.2)]
    bmesh.ops.delete(bm, geom=kill, context="FACES")
    bm.to_mesh(me)
    bm.free()
    me.shade_smooth()
    me.update()
    zs = [v.co.z for v in me.vertices]
    print(f"[cenario] base: {len(zs)} vertices, {len(me.polygons)} faces ({len(kill)} sob o bloco removidas), z {min(zs):.2f}..{max(zs):.2f} m")
    # O RTX do Isaac le as texturas pelo primvar "st" (o exportador USD do
    # Blender chama assim a camada UV ativa). Com dois materiais de escala
    # diferente, separa a base em um objeto por material, cada um com uma
    # unica camada UV (a sua) renomeada para "UVMap".
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.mesh.separate(type="MATERIAL")
    bpy.ops.object.mode_set(mode="OBJECT")
    parts = [o for o in bpy.context.selected_objects if o.type == "MESH"]
    out = []
    for o in parts:
        mname = o.data.materials[0].name if o.data.materials else ""
        key = next((k for k, t in TEX.items() if mname.startswith(t["id"])), "grama")
        o.name = o.data.name = f"{NAME}_{key}"
        for layer in [l for l in o.data.uv_layers if l.name != f"uv_{key}"]:
            o.data.uv_layers.remove(layer)
        o.data.uv_layers[0].name = "UVMap"
        o.data.uv_layers[0].active = True
        o.data.uv_layers[0].active_render = True
        for n in o.data.materials[0].node_tree.nodes:
            if n.type == "UVMAP":
                n.uv_map = "UVMap"
        out.append(o)
        print(f"[cenario] base/{key}: {len(o.data.polygons)} faces, uv {[l.name for l in o.data.uv_layers]}")
    return out


def import_block():
    before = set(bpy.data.objects)
    bpy.ops.wm.usd_import(filepath=str(BLOCK_USD), import_materials=True)
    objs = [o for o in bpy.data.objects if o not in before and o.type == "MESH"]
    for o in objs:
        o.name = "bloco_deslizamento"
    print(f"[cenario] bloco Meshy importado: {[len(o.data.polygons) for o in objs]} faces")
    block_edges(objs[0])
    return objs


def block_edges(ob, step=1.0):
    """Mede a altura do topo das 4 paredes do bloco (bins de `step` m)."""
    import numpy as np
    me = ob.data
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3) @ np.array(ob.matrix_world.to_3x3()).T + np.array(ob.matrix_world.translation)
    top = co[co[:, 2] > -4.9]

    def table(mask, axis):
        pts = top[mask]
        out = []
        lo, hi = pts[:, axis].min(), pts[:, axis].max()
        b = lo
        while b < hi:
            sel = pts[(pts[:, axis] >= b) & (pts[:, axis] < b + step)]
            if len(sel):
                out.append((b + step / 2, max(-0.4, float(sel[:, 2].max()))))
            b += step
        return out

    EDGES["sul"] = table(top[:, 1] < BLOCK["y0"] + 0.3, 0)
    EDGES["norte"] = table(top[:, 1] > BLOCK["y1"] - 0.3, 0)
    EDGES["frente"] = table(top[:, 0] < BLOCK["x0"] + 0.3, 1)
    EDGES["fundo"] = table(top[:, 0] > BLOCK["x1"] - 0.3, 1)
    for k, t in EDGES.items():
        print(f"[cenario] borda {k}: z {min(z for _, z in t):.1f}..{max(z for _, z in t):.1f} m ({len(t)} bins)")


def ground_z(scene, x, y):
    deps = bpy.context.evaluated_depsgraph_get()
    hit, loc, *_ = scene.ray_cast(deps, Vector((x, y, 60.0)), Vector((0, 0, -1)))
    return loc.z if hit else BASE_Z


def find_glb(job):
    d = MESHY / job
    return next(iter(sorted(d.glob("*.glb"))), None) if d.is_dir() else None


def import_props(scene, base):
    rng = random.Random(42)
    placed = []
    for job, p in PROPS.items():
        glb = find_glb(job)
        if not glb:
            print(f"[cenario] AVISO: prop '{job}' sem GLB em meshy_output/{job}/ — pulado")
            continue
        before = set(bpy.data.objects)
        bpy.ops.import_scene.gltf(filepath=str(glb))
        new = [o for o in bpy.data.objects if o not in before]
        meshes = [o for o in new if o.type == "MESH"]
        for o in new:
            if o.type != "MESH":
                for ch in o.children:
                    ch.parent = None
                bpy.data.objects.remove(o)
        bpy.context.view_layer.objects.active = meshes[0]
        for o in meshes:
            o.select_set(True)
        if len(meshes) > 1:
            bpy.ops.object.join()
        src = bpy.context.active_object
        src.name = job
        bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
        # Meshy 7.1 entrega 1-2 M triangulos; reduz para o orcamento do prop
        # (o detalhe fino fica no normal map).
        nf = len(src.data.polygons)
        if nf > p.get("faces", 80000):
            mod = src.modifiers.new("dec", "DECIMATE")
            mod.ratio = p.get("faces", 80000) / nf
            bpy.ops.object.modifier_apply(modifier=mod.name)
            print(f"[cenario] prop {job}: decimado {nf} -> {len(src.data.polygons)} faces")
        dims = src.dimensions
        k = p["size_m"] / (dims.z if p.get("altura") else max(dims.x, dims.y))
        src.scale = (k, k, k)
        bpy.ops.object.transform_apply(scale=True)
        # origem na base (z min) e centro xy
        bb = [src.matrix_world @ Vector(c) for c in src.bound_box]
        zmin = min(v.z for v in bb)
        cx = (min(v.x for v in bb) + max(v.x for v in bb)) / 2
        cy = (min(v.y for v in bb) + max(v.y for v in bb)) / 2
        for v in src.data.vertices:
            v.co -= Vector((cx, cy, zmin))
        spots = p["at"]
        if spots == "mata":
            spots = []
            for _ in range(60):
                x, y = rng.uniform(X0 + 8, 40.0), rng.uniform(Y0 + 6, -44.0)
                spots.append((x, y, rng.uniform(0, 360)))
            for _ in range(18):
                x, y = rng.uniform(X0 + 6, -38.0), rng.uniform(-40.0, Y1 - 8)
                spots.append((x, y, rng.uniform(0, 360)))
        for i, (x, y, yaw) in enumerate(spots):
            ob = src if i == 0 else src.copy()
            if i:
                bpy.context.collection.objects.link(ob)
                ob.name = f"{job}_{i:02d}"
            s = rng.uniform(0.8, 1.15) if spots is not p["at"] else 1.0
            ob.scale = (s, s, s)
            ob.rotation_euler = (0, 0, math.radians(yaw))
            ob.location = (x, y, ground_z(scene, x, y) - p["afundar"] * s)
            placed.append(ob)
        print(f"[cenario] prop {job}: {len(src.data.polygons)} faces, {len(spots)} instancia(s), escala {k:.3f}")
    return placed


def export_heightmap(scene, fp: Path, step: float = 1.0):
    """Altura do solo (terreno + bloco, sem props) em grade de `step` m, por
    raycast de cima; usado pelo app para apoiar pessoas estaticas no relevo."""
    import json
    deps = bpy.context.evaluated_depsgraph_get()
    nx, ny = int((X1 - X0) / step) + 1, int((Y1 - Y0) / step) + 1
    zs = []
    for j in range(ny):
        for i in range(nx):
            hit, loc, *_ = scene.ray_cast(deps, Vector((X0 + i * step, Y0 + j * step, 80.0)), Vector((0, 0, -1)))
            zs.append(round(loc.z, 3) if hit else None)
    fp.write_text(json.dumps({"x0": X0, "y0": Y0, "step": step, "nx": nx, "ny": ny,
                              "order": "linha j (y) depois coluna i (x)", "z": zs}), encoding="utf-8")
    print(f"[cenario] heightmap {nx}x{ny} @ {step} m -> {fp.name}")


def export(objs):
    OUT.mkdir(parents=True, exist_ok=True)
    for o in bpy.data.objects:
        o.hide_set(False)
        o.hide_render = False
        o.select_set(o in objs)
    bpy.context.view_layer.objects.active = objs[0]
    fp = OUT / f"{NAME}.usd"
    bpy.ops.wm.usd_export(
        filepath=str(fp), selected_objects_only=True, export_materials=True,
        generate_preview_surface=True, export_textures_mode="NEW", overwrite_textures=True,
        relative_paths=True, export_normals=True, export_uvmaps=True, export_lights=False,
        export_cameras=False, root_prim_path="/" + NAME, convert_orientation=False,
        use_instancing=True,
    )
    print(f"[cenario] exportado {fp} ({fp.stat().st_size // 1024} KiB)")
    return fp


def add_collision(fp: Path):
    """Autora colisao estatica (triangle mesh) em todas as malhas do USD."""
    from pxr import Usd, UsdPhysics
    stage = Usd.Stage.Open(str(fp))
    n = 0
    for prim in stage.Traverse():
        if prim.GetTypeName() == "Mesh":
            UsdPhysics.CollisionAPI.Apply(prim)
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("none")
            n += 1
    stage.GetRootLayer().Save()
    print(f"[cenario] colisao aplicada em {n} malhas")


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    block = import_block()      # antes da base: mede as bordas do bloco
    base = make_base()
    objs = base + block
    bpy.context.view_layer.update()
    export_heightmap(scene, OUT / "heightmap.json")   # so terreno + bloco
    if not os.getenv("CENARIO_SEM_PROPS"):
        objs += import_props(scene, base)
    fp = export(objs)
    add_collision(fp)
    print("[cenario] concluido; agora rode assets/terrains/make_ira_env.py")


if __name__ == "__main__" and bpy.app.background:
    main()
