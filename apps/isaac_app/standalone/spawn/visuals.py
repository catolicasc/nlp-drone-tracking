"""Visuais opcionais (so aparencia) para o drone e a camera.

O Pegasus/PX4 continua a usar a fisica do Iris; aqui apenas referenciamos um
USD bonito (gerado no Meshy + Blender, ver scripts/blender/prep_drone_assets.py)
dentro do prim que se move e escondemos as malhas originais.
"""
from __future__ import annotations

from pathlib import Path

import omni.usd
from pxr import UsdGeom


def _stage():
    return omni.usd.get_context().get_stage()


def resolve_asset_path(usd_path: str | Path, project_root: str | None = None) -> str | None:
    """Caminho local (absoluto ou relativo a project_root), URL (http/omniverse)
    ou caminho do catalogo do Isaac Sim (`/Isaac/Sensors/...`, resolvido com
    get_assets_root_path). None se um arquivo local nao existe."""
    s = str(usd_path).strip()
    if not s:
        return None
    if s.startswith(("http://", "https://", "omniverse://")):
        return s
    if s.startswith("/Isaac/"):
        try:
            from isaacsim.storage.native import get_assets_root_path

            root = get_assets_root_path()
        except Exception:  # noqa: BLE001
            root = None
        if not root:
            print(f"[visual] assets root do Isaac indisponivel; nao consigo resolver {s}")
            return None
        return f"{root}{s}"
    path = Path(s)
    if not path.is_absolute() and project_root:
        path = Path(project_root) / path
    if not path.exists():
        print(f"[visual] {path} nao encontrado; mantendo visual padrao")
        return None
    return str(path)


def attach_visual(
    parent_prim_path: str,
    usd_path: str | Path,
    name: str = "visual",
    *,
    prim_in_usd: str | None = None,
    translation=None,
    rotate_xyz_deg=None,
    scale: float | None = None,
    project_root: str | None = None,
) -> str | None:
    """Referencia `usd_path` (ou so `prim_in_usd` dele) em `<parent>/<name>`.

    `translation`/`rotate_xyz_deg` (xformOp:rotateXYZ, graus) e `scale` sao
    aplicados no prim da referencia, no frame do pai. Retorna o caminho do
    prim ou None se o asset nao foi resolvido."""
    from pxr import Gf, Sdf

    resolved = resolve_asset_path(usd_path, project_root)
    if not resolved:
        return None
    stage = _stage()
    prim_path = f"{parent_prim_path}/{name}"
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        # a referencia fica num filho: assim os xformOps proprios do prim
        # referenciado (ex. rotateXYZ do Visual da D455) sao preservados e os
        # nossos ops ficam no pai, sem sobrescrever o xformOpOrder dele.
        prim = stage.DefinePrim(prim_path, "Xform")
        ref = stage.DefinePrim(f"{prim_path}/asset", "Xform")
        if prim_in_usd:
            ref.GetReferences().AddReference(resolved, Sdf.Path(prim_in_usd))
        else:
            ref.GetReferences().AddReference(resolved)
    _strip_physics(prim)
    xf = UsdGeom.Xformable(prim)
    if translation is not None or rotate_xyz_deg is not None or scale is not None:
        xf.ClearXformOpOrder()
        if translation is not None:
            xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in translation]))
        if rotate_xyz_deg is not None:
            xf.AddRotateXYZOp().Set(Gf.Vec3f(*[float(v) for v in rotate_xyz_deg]))
        if scale is not None:
            xf.AddScaleOp().Set(Gf.Vec3f(float(scale), float(scale), float(scale)))
    tail = resolved.replace("\\", "/").rsplit("/", 1)[-1]
    print(f"[visual] {tail}{(' ' + prim_in_usd) if prim_in_usd else ''} em {prim_path}")
    return prim_path


def _strip_physics(root_prim) -> int:
    """Remove APIs/atributos de fisica do visual referenciado: a D455 do
    catalogo traz PhysicsMassAPI com massa 0 e inercia (0,0,0) nas malhas, o
    que corrompe a massa do corpo do Iris (o drone arma mas nao sobe)."""
    from pxr import Usd, UsdPhysics

    n = 0
    for prim in Usd.PrimRange(root_prim):
        for api in (UsdPhysics.MassAPI, UsdPhysics.RigidBodyAPI, UsdPhysics.CollisionAPI, UsdPhysics.MeshCollisionAPI):
            if prim.HasAPI(api):
                prim.RemoveAPI(api)
                n += 1
        for attr in prim.GetAttributes():
            if attr.GetName().startswith("physics:") and attr.HasAuthoredValue():
                attr.Block()
    if n:
        print(f"[visual] {n} APIs de fisica removidas sob {root_prim.GetPath()}")
    return n


def hide_meshes_under(prim_path: str, skip_prefix: str | None = None) -> int:
    """Torna invisiveis as malhas sob `prim_path` (colisao/fisica nao mudam)."""
    stage = _stage()
    root = stage.GetPrimAtPath(prim_path)
    if not root.IsValid():
        return 0
    n = 0
    for prim in Usd_PrimRange(root):
        p = str(prim.GetPath())
        if skip_prefix and p.startswith(skip_prefix):
            continue
        if prim.IsA(UsdGeom.Mesh):
            UsdGeom.Imageable(prim).MakeInvisible()
            n += 1
    return n


def Usd_PrimRange(root):
    from pxr import Usd

    return Usd.PrimRange(root)
