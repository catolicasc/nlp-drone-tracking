#!/usr/bin/env python3
"""Prepara os visuais do drone (Blender 5.x headless) a partir dos GLBs Meshy.

  meshy_output/drone_sar/drone_sar.glb   -> assets/drones/sar_quad/sar_quad.usd
  meshy_output/gimbal_cam/gimbal_cam.glb -> assets/drones/gimbal_cam/gimbal_cam.usd

sar_quad: visual que substitui o Iris do Pegasus (so aparencia; a fisica
continua a do Iris). Escalado para a envergadura do Iris (~0,55 m entre
motores), eixo +X = frente, centro do corpo na origem, patins em z = -0,06 m.

gimbal_cam: visual montado sob o prim da camera (frame USD de camera: olha
para -Z, +Y para cima). O modelo e orientado com a lente para -Z e o suporte
para +Y; origem no centro do gimbal.

Uso:
  "C:/Program Files/Blender Foundation/Blender 5.3/blender.exe" -b --python scripts/blender/prep_drone_assets.py
"""
from __future__ import annotations

from pathlib import Path

import bpy
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
MESHY = ROOT / "meshy_output"
OUT = ROOT / "apps" / "isaac_app" / "standalone" / "assets" / "drones"

ASSETS = {
    # nome: (glb, tamanho real do maior lado XY em m, faces, orientacao)
    "sar_quad": dict(glb=MESHY / "drone_sar" / "drone_sar.glb", size_m=0.62, faces=150000, kind="drone"),
    "gimbal_cam": dict(glb=MESHY / "gimbal_cam" / "gimbal_cam.glb", size_m=0.085, faces=40000, kind="camera"),
}


def import_glb(glb: Path, name: str):
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=str(glb))
    new = [o for o in bpy.data.objects if o not in before]
    meshes = [o for o in new if o.type == "MESH"]
    for o in new:
        if o.type != "MESH":
            for ch in o.children:
                ch.parent = None
            bpy.data.objects.remove(o)
    for o in bpy.data.objects:
        o.select_set(o in meshes)
    bpy.context.view_layer.objects.active = meshes[0]
    if len(meshes) > 1:
        bpy.ops.object.join()
    ob = bpy.context.active_object
    ob.name = ob.data.name = name
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    return ob


def decimate(ob, faces: int):
    nf = len(ob.data.polygons)
    if nf > faces:
        mod = ob.modifiers.new("dec", "DECIMATE")
        mod.ratio = faces / nf
        bpy.ops.object.modifier_apply(modifier=mod.name)
        print(f"[drone] {ob.name}: decimado {nf} -> {len(ob.data.polygons)} faces")


def bounds(ob):
    bb = [Vector(c) for c in ob.bound_box]
    lo = Vector((min(v.x for v in bb), min(v.y for v in bb), min(v.z for v in bb)))
    hi = Vector((max(v.x for v in bb), max(v.y for v in bb), max(v.z for v in bb)))
    return lo, hi


def prep_drone(ob, size_m: float):
    """Meshy entrega Y-up (glTF) -> o importador ja converte para Z-up.
    A frente do modelo (gimbal/LEDs) deve ficar em +X: a referencia foi
    gerada em 3/4 e o Meshy costuma por a frente em -Y; medimos e giramos."""
    lo, hi = bounds(ob)
    dims = hi - lo
    # maior lado horizontal -> envergadura
    k = size_m / max(dims.x, dims.y)
    ob.scale = (k, k, k)
    bpy.ops.object.transform_apply(scale=True)
    # frente: o lado com o gimbal (mais baixo) e assimetrico; usamos a
    # heuristica de que a frente do Meshy image-to-3d fica em -Y -> girar +90 Z
    ob.rotation_euler = (0, 0, 1.5707963)
    bpy.ops.object.transform_apply(rotation=True)
    ob.data.update()
    lo, hi = bounds(ob)
    c = (lo + hi) / 2
    # centro XY na origem; patins em z=-0,06 (corpo do Iris vai de -0,067 a 0,047)
    for v in ob.data.vertices:
        v.co -= Vector((c.x, c.y, lo.z + 0.06))
    ob.data.update()
    lo, hi = bounds(ob)
    print(f"[drone] sar_quad: x {lo.x:.3f}..{hi.x:.3f} y {lo.y:.3f}..{hi.y:.3f} z {lo.z:.3f}..{hi.z:.3f} m")


def prep_camera(ob, size_m: float):
    """Lente para -Z, suporte para +Y, origem no topo do suporte."""
    lo, hi = bounds(ob)
    dims = hi - lo
    k = size_m / dims.z  # altura total do gimbal
    ob.scale = (k, k, k)
    bpy.ops.object.transform_apply(scale=True)
    # modelo importado: lente em -Y (frente do Meshy), cima em +Z.
    # queremos: frente -> -Z, cima -> +Y, i.e. (x,y,z) -> (x, z, y)?? mapeamento:
    #   frente modelo -Y deve virar -Z  => Y -> Z
    #   cima modelo +Z deve virar +Y    => Z -> Y
    #   X mantem... mas isso inverte a quiralidade; X -> -X para manter.
    m = Matrix(((-1, 0, 0), (0, 0, 1), (0, 1, 0)))
    for v in ob.data.vertices:
        v.co = m @ v.co
    for p in ob.data.polygons:
        p.flip()
    ob.data.update()
    lo, hi = bounds(ob)
    # origem no centro do gimbal (o prim da camera fica no centro da lente)
    c = (lo + hi) / 2
    for v in ob.data.vertices:
        v.co -= c
    ob.data.update()
    lo, hi = bounds(ob)
    print(f"[drone] gimbal_cam: x {lo.x:.3f}..{hi.x:.3f} y {lo.y:.3f}..{hi.y:.3f} z {lo.z:.3f}..{hi.z:.3f} m")


def export(ob, name: str):
    out = OUT / name
    out.mkdir(parents=True, exist_ok=True)
    for o in bpy.data.objects:
        o.hide_set(False)
        o.hide_render = False
        o.select_set(o is ob)
    bpy.context.view_layer.objects.active = ob
    fp = out / f"{name}.usd"
    bpy.ops.wm.usd_export(
        filepath=str(fp), selected_objects_only=True, export_materials=True,
        generate_preview_surface=True, export_textures_mode="NEW", overwrite_textures=True,
        relative_paths=True, export_normals=True, export_uvmaps=True, export_lights=False,
        export_cameras=False, root_prim_path="/" + name, convert_orientation=False,
    )
    print(f"[drone] exportado {fp} ({fp.stat().st_size // 1024} KiB)")


def main():
    for name, a in ASSETS.items():
        bpy.ops.wm.read_factory_settings(use_empty=True)
        if not a["glb"].exists():
            print(f"[drone] AVISO: {a['glb']} ausente; pulando {name}")
            continue
        ob = import_glb(a["glb"], name)
        decimate(ob, a["faces"])
        (prep_drone if a["kind"] == "drone" else prep_camera)(ob, a["size_m"])
        export(ob, name)


if __name__ == "__main__" and bpy.app.background:
    main()
