#!/usr/bin/env python3
"""Gera <terreno>/ira_env.usda para cada terreno em assets/terrains/.

O pipeline IRA (pessoas animadas) abre um USD como stage raiz e assa o NavMesh
nele ANTES de o app carregar qualquer outra coisa — por isso o terreno precisa
estar no stage raiz, não referenciado depois. Cada ira_env.usda espelha o
assets/ira_ground.usda (PhysicsScene, DomeLight, NavMeshVolume) e troca o chão
plano pelo terreno exportado do Blender, com colisão de malha estática.

Uso: python3 make_ira_env.py   (sem dependências; roda em qualquer Python 3)
"""
from pathlib import Path

HERE = Path(__file__).resolve().parent

TEMPLATE = """#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    doc = "Gerado por make_ira_env.py — nao editar a mao; edite o template."
)

def Xform "World"
{{
    # Ver notas em ../../ira_ground.usda (gravidade, NavMesh, colisao).
    def PhysicsScene "PhysicsScene"
    {{
        vector3f physics:gravityDirection = (0, 0, -1)
        float physics:gravityMagnitude = 9.81
    }}{ground}

    # Terreno gerado no Blender ({name}.usd, {dims}, Z-up, metros).
    # A malha recebe colisao estatica (triangle mesh) para o drone e e a
    # superficie que o baker do NavMesh coleta para as pessoas.
    def Xform "Terrain" (
        prepend references = @./{name}.usd@
    )
    {{
        over "{name}"
        {{
            over "{name}" (
                prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI"]
            )
            {{
                uniform token physics:approximation = "none"
            }}
        }}
    }}

    def Xform "Light"
    {{
        def DomeLight "DomeLight"
        {{
            float inputs:intensity = 5000
            color3f inputs:color = (1, 1, 1)
        }}
    }}

    # Volume do NavMesh: cobre o spawn_area (+-{half} m) e a faixa de altura do
    # terreno (z de -2 a +{ztop} m).
    def NavMeshVolume "NavMeshVolume" (
        prepend apiSchemas = ["NavMeshAreaAPI"]
    )
    {{
        uniform token nav:volume:type = "Include"
        float3[] extent = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]
        double3 xformOp:translate = ({navx}, {navy}, {zc})
        float3 xformOp:scale = ({vol}, {voly}, {vz})
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }}
}}
"""

SIZE_M = 80
HALF_NAV_M = 20   # igual a spawn_area_half_extent_m do sim.yaml
Z_TOP = 8.0

# Chao plano extra (mesmo padrao do ira_ground.usda) para terrenos que nao
# cobrem a area de spawn/NavMesh inteira. Os terrenos procedurais de 80 m nao
# precisam; o bloco do deslizamento (Meshy) ocupa so x = 8..61 m.
GROUND = """

    # Chao plano {g} m x {g} m em z=0 em volta do terreno: Mesh com normals
    # faceVarying (requisito do baker do NavMesh) + Cube so para a fisica.
    def Mesh "DefaultGroundPlane"
    {{
        int[] faceVertexCounts = [4]
        int[] faceVertexIndices = [0, 1, 3, 2]
        normal3f[] normals = [(0, 0, 1), (0, 0, 1), (0, 0, 1), (0, 0, 1)] (
            interpolation = "faceVarying"
        )
        point3f[] points = [(-{h}, -{h}, {gz}), ({h}, -{h}, {gz}), (-{h}, {h}, {gz}), ({h}, {h}, {gz})]
        color3f[] primvars:displayColor = [(0.42, 0.36, 0.27)]
        uniform token subdivisionScheme = "none"
    }}

    def Cube "PhysicsGround" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {{
        double size = {g}
        double3 xformOp:translate = (0, 0, {zc})  # topo em z={gz}
        float3 xformOp:scale = (1, 1, 0.02)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }}"""

# Excecoes por terreno: descricao das dimensoes e lado do chao plano extra (m).
SPECIAL = {
    "terreno_deslizamento": {"dims": "53 m x 40 m x 26 m, bloco Meshy", "ground": 120},
    # Cenario completo (scripts/blender/gen_cenario.py): base 160 x 120 m + bloco
    # Meshy + props; colisao ja autorada em todas as malhas do USD.
    # ground_z -1: o leque de lama em frente ao bloco fica ate ~0,6 m abaixo
    # de zero; o chao plano fica abaixo do terreno em toda a area.
    # NavMesh cobre clareira + leque + estrada (y=-38) + borda da mata (y=-45): x[-56,36] y[-52,20] z[-3.5,10.5].
    "cenario_deslizamento": {"dims": "160 m x 120 m x 22 m, cenario completo", "ground": 300, "ground_z": -1.0,
                             "nav": {"center": (-10.0, -16.0, 3.5), "scale": (92.0, 72.0, 14.0)}},
}

def _ground(g, gz=0.0):
    if not g:
        return ""
    return GROUND.format(g=g, h=g // 2, gz=gz, zc=gz - 0.01 * g)

def main() -> None:
    for usd in sorted(HERE.glob("*/*.usd")):
        name = usd.stem
        if usd.parent.name != name:
            continue
        vz = Z_TOP + 2.0
        out = usd.parent / "ira_env.usda"
        spec = SPECIAL.get(name, {})
        nav = spec.get("nav")
        navx, navy, zc = (nav["center"] if nav else (0.0, 0.0, (Z_TOP - 2.0) / 2.0))
        vol, voly, vz = (nav["scale"] if nav else (2 * HALF_NAV_M, 2 * HALF_NAV_M, vz))
        out.write_text(
            TEMPLATE.format(name=name, dims=spec.get("dims", f"{SIZE_M} m x {SIZE_M} m"),
                            ground=_ground(spec.get("ground"), spec.get("ground_z", 0.0)), half=HALF_NAV_M, ztop=Z_TOP,
                            zc=zc, vol=vol, voly=voly, vz=vz, navx=navx, navy=navy),
            encoding="utf-8", newline="\n",
        )
        print("gerado", out.relative_to(HERE.parent.parent))

if __name__ == "__main__":
    main()
