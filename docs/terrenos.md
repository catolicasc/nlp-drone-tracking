# Terrenos gerados (Blender → USD → Isaac Sim)

Três terrenos de 80 m × 80 m com relevo procedural e texturas PBR reais
(Poly Haven, CC0), prontos para o pipeline de pessoas animadas (IRA) e para o
drone. Gerados em 2026-12-01 com Blender 5.3 via MCP for Blender; a geração é
reproduzível por script (ver §3).

| Nome (`world.terrain`) | Relevo | Textura (Poly Haven) | Uso sugerido |
|---|---|---|---|
| `terreno_campo_ondulado` | até 1,8 m, colinas suaves | `rocky_terrain_02` (aérea, 90 m, 4k) | baseline "campo" com oclusão leve |
| `terreno_colinas_rochosas` | até 3,0 m, colinas marcadas | `rocky_terrain_03` (aérea, 90 m, 4k) | oclusão forte; fundo rochoso dificulta detecção |
| `terreno_campo_seco` | até 0,5 m, micro-relevo | `dry_ground_rocks` (4 m, tileada 20×, 2k) | quase plano; contraste pessoa/solo alto |
| `terreno_deslizamento` | bloco 53 × 40 m, até ~20 m acima do chão, a +X do drone | Meshy PBR 4k (base color, normal, metal/rough) | busca em área de deslizamento; ver §4.1 |
| `cenario_deslizamento` | **cenário completo** 160 × 120 m: encosta a +X com o bloco acima encaixado, clareira plana (r 14 m), leque de lama, estrada ao sul, mata, casa colapsada, pickup tombada, entulho | Poly Haven `aerial_grass_rock` (15 m, 4k) + `brown_mud_rocks_01` (3 m, 2k) + Meshy | missão de busca e resgate completa; ver §4.2 |

![Colinas rochosas vistas da câmera do drone a ~7 m](img/terreno_colinas_rochosas_voo_8m.jpg)
![Pessoas IRA caminhando sobre o relevo](img/terreno_colinas_rochosas_pessoas.jpg)

Propriedades comuns (`scripts/blender/gen_terrenos.py`):
- grid 161×161 vértices (0,5 m), Z-up, metros, normais por vértice;
- centro plano num raio de 4–8 m (pad de decolagem/pouso; o drone nasce em
  z = 1 m), relevo cresce até ~18 m do centro e volta a z = 0,05 m nas bordas
  para encontrar o `DefaultGroundPlane` do Isaac;
- base em z = 0,05 m: o terreno fica sempre *acima* do plano de 250 m que o
  `main.py` cria, sem z-fighting;
- declives < ~20°, dentro do limite do baker de NavMesh (pessoas caminham).

## 1. Usar no simulador

`config/sim.yaml`:

```yaml
world:
  terrain: "terreno_colinas_rochosas"   # "" = chão plano (ira_ground.usda)
```

- **Pessoas animadas (`people.animated: true`)**: o IRA abre
  `assets/terrains/<nome>/ira_env.usda` como stage raiz (no lugar de
  `ira_ground.usda`). Esse arquivo referencia o terreno com colisão de malha
  estática, mantém `PhysicsScene`, `DomeLight` e um `NavMeshVolume` de
  40 × 40 × 10 m. O NavMesh é assado sobre o relevo e os personagens nascem
  e caminham sobre ele.
- **Pessoas estáticas**: `main.py` referencia o terreno em `/World/Terrain`
  e aplica `PhysicsCollisionAPI`/`PhysicsMeshCollisionAPI` (approximation
  `none`). Limitação: o `person_spawner` usa `people.z` fixo; em terreno com
  relevo use o modo animado.

Validação (2026-12-01, `terreno_colinas_rochosas`, headless, Windows+WSL):
`[ira] NavMesh assada com sucesso`, 10 pessoas carregadas, câmera 8–15 Hz no
WSL, `v2_smoke_test.sh --fly --alt 8` → z = 7,3 m e pouso OK.

## 2. Arquivos

```
apps/isaac_app/standalone/assets/terrains/
├── make_ira_env.py              # gera ira_env.usda de cada terreno
└── <nome>/
    ├── <nome>.usd               # malha + UsdPreviewSurface (export do Blender)
    ├── textures/*.jpg           # Diffuse / nor_gl / Rough (Poly Haven, CC0)
    └── ira_env.usda             # stage raiz para o IRA (gerado)
scripts/blender/gen_terrenos.py  # geração reproduzível (Blender 5.x headless)
```

Tamanho: ~80 MB no total (texturas 4k). O `.blend` de origem fica fora do
repo (`*.blend` está no `.gitignore`).

## 3. Regenerar ou criar um terreno novo

```bash
# Windows (Git Bash); Blender 5.x
"/c/Program Files/Blender Foundation/Blender 5.3/blender.exe" -b --python scripts/blender/gen_terrenos.py
python apps/isaac_app/standalone/assets/terrains/make_ira_env.py
```

- `TERRENOS=terreno_campo_seco` gera só um; `TERRENOS_RES=2k` reduz as texturas.
- Novo terreno: adicione uma entrada em `TERRENOS` no script (relevo, seed,
  escala do ruído, id da textura Poly Haven e tamanho real dela) e rode os
  dois comandos. A textura é baixada da API pública da Poly Haven.
- Alternativa interativa: com o Blender aberto e o addon *MCP for Blender*
  ligado, as mesmas funções ficam em `bpy.app.driver_namespace["terrenos"]`;
  o `import_asset` do MCP (Poly Haven) também aplica materiais compatíveis
  com o export USD.

## 4. Meshy / geração por IA

O addon MCP for Blender suporta Meshy, Hyper3D, Tripo e Hunyuan3D
(`generate_3d`) e World Labs (`generate_gaussian_world`), mas todos exigem
chave de API própria (Preferences → Add-ons → MCP for Blender → *Meshy API
Key*, ou variável `BLENDERMCP_MESHY_API_KEY`). Nesta máquina nenhuma chave
está configurada. Quando houver:
- `generate_3d` gera **um objeto** por chamada (rochas, árvores, ruínas,
  veículo abandonado…) — bom para povoar o terreno com oclusores, não para o
  chão em si; importar e exportar junto com o terreno no mesmo USD;
- splats gaussianos do World Labs não servem para colisão/NavMesh.

### 4.1 `terreno_deslizamento` (Meshy, 2026-12-01)

Encosta com deslizamento severo (argila vermelho-acastanhada, trincas,
ravinas, degraus de solo deslocado, leque de lama e blocos de rocha no pé),
gerada com o **Meshy CLI** (não pelo addon): text-to-image (referência
aprovada) → image-to-3d `meshy-7.1` + textura `meshy-7` PBR 4k com
`remove-lighting` (39 créditos). Tasks: imagem `01a23382-5131-7641-8e0d-28e0eaa963a3`,
modelo `01a23383-462a-706d-ba2f-904587e14ee0`.

Pós-processamento no Blender 5.3: vértices soldados (malha fechada, uma ilha),
escala real 40 × 53,3 × 25,8 m, redução para 300 k triângulos (o detalhe fino
fica no normal map), texturas convertidas para JPG.

Posicionamento (já aplicado nos vértices do USD):
- bloco em x = 8…61 m, y = ±20 m; o **pé do deslizamento fica de frente para
  o drone** (spawn em (0, 0, 1), olhando +X), a 8 m dele;
- base afundada 5,2 m (z = −5,2) para o leque de lama encontrar o chão em
  z ≈ 0; o topo intacto (grama) fica a ~20 m;
- o terreno não cobre a origem, então o `ira_env.usda` dele inclui um chão
  plano de 120 m (`SPECIAL` em `make_ira_env.py`); no modo estático o
  `DefaultGroundPlane` de 250 m do `main.py` cumpre o papel;
- a colisão (`PhysicsMeshCollisionAPI`, approximation `none`) também está
  autorada na própria malha do USD.

Limites: as paredes do deslizamento passam de 20–40° e o NavMesh só cobre o
chão plano e o pé do leque; as pessoas IRA não sobem a encosta. Rochas são
parte da superfície (não são corpos rígidos). Topologia é a do Meshy
(triângulos irregulares), não um grid.

### 4.2 `cenario_deslizamento` (cenário completo, 2026-12-01)

Cenário único que cobre todo o envelope de voo do agente (raio 15 m, 0,5–10 m
de altura, pegada da câmera até ~80 m) e a área das pessoas. Montado por
`scripts/blender/gen_cenario.py` (Blender 5.3 headless, ~4 min):

```
"C:/Program Files/Blender Foundation/Blender 5.3/blender.exe" -b --python scripts/blender/gen_cenario.py
python apps/isaac_app/standalone/assets/terrains/make_ira_env.py
```

![Vista geral](img/cenario_deslizamento_vista_geral.jpg)
![Casa colapsada na borda do leque de lama](img/cenario_deslizamento_casa.jpg)
![Câmera do drone a 10 m, olhando a encosta](img/cenario_deslizamento_drone_10m.jpg)
![Isaac Sim headless: câmera do drone a 6 m sobre o leque de lama, com entulho e uma vítima estática](img/cenario_deslizamento_isaac_voo_6m.jpg)

Validação headless (2026-12-01): NavMesh assou, 10 pessoas IRA na clareira,
5 vítimas estáticas nas zonas, câmera a ~7 Hz, decolagem OFFBOARD a 6 m via
`scripts/v2_smoke_test.sh --fly --alt 6` (com vLLM ocupando 24 GB da GPU).
Reinicie PX4 e MAVROS a cada novo Isaac (o lockstep não sobrevive à troca
de simulador).

Layout (metros, drone na origem olhando +X, Z-up):

| Zona | Posição | Conteúdo |
|---|---|---|
| clareira | r < 14 m do centro | plana (z = 0,05), pad de decolagem e NavMesh das pessoas IRA (wander) |
| leque de lama | x −4…32, \|y\| < 26 | material de lama, chão rebaixado 0,3 m fora da clareira |
| bloco Meshy | x 8…61, y ±20 | `terreno_deslizamento` reaproveitado (300 k tris); a base é cortada sob ele e levada à altura do topo das paredes (medida na malha) |
| encosta | x > 4 | sobe de 0 a 20,4 m (perfil das bordas do bloco), planalto até x 85, desce até x 100 (atrás da crista) |
| estrada de terra | y = −38 ± 3, x < 45 | faixa de lama, 10 cm rebaixada |
| mata | y < −44 e x < −38 | 78 eucaliptos (Meshy, smart topology 10,8 k faces, 16 m) |
| props | casa (14, −25), pickup (4, 13), entulho (10, −9), (19, 7), (−6, 24) | Meshy 7.1 + PBR 2k, decimados para 120 k / 80 k / 60 k faces, apoiados por raycast |

Arquivos em `assets/terrains/cenario_deslizamento/`: `cenario_deslizamento.usd`
(40 MB, 86 malhas com colisão estática autorada), `textures/` (~80 MB),
`heightmap.json` (grade 1 m de terreno + bloco, sem props) e `ira_env.usda`
(chão plano de 300 m em z = −1 porque o leque fica até 0,6 m abaixo de zero).

Geração Meshy (CLI 0.8.9, 141 créditos no total): 4 imagens de referência
`gpt-image-2-5-flare` (9 créditos cada, aprovadas visualmente) → `image-to-3d`
`meshy-7.1` + `meshy-7` PBR 2k (30 créditos cada) para casa, pickup e entulho,
e `meshy-t2` smart topology + `meshy-n1` (15 créditos) para a árvore. GLBs e
sidecars `*_meta.json` (ids das tasks) em `meshy_output/<prop>/`; refs em
`meshy_output/ref_<prop>/`. Para trocar um prop basta pôr outro GLB na pasta
e rodar o script.

Pessoas: o grupo IRA (`people.count`) continua a andar só na clareira
(NavMesh ±20 m); as **vítimas estáticas** (`people.victims` no `sim.yaml`)
são sorteadas nas zonas da catástrofe (leque, estrada, casa, borda da mata)
com z lido do `heightmap.json` (ver `_setup_victims` no `main.py`). Pontos
acima de `max_z_m` (topo do bloco) são descartados.

Lições do export: o RTX lê a textura pelo primvar `st`, e o exportador USD do
Blender só chama de `st` a camada UV ativa de cada malha — por isso a base é
separada em um objeto por material (`_grama`, `_lama`), cada um com uma única
camada UV já escalada; o nó Mapping não é exportado. Blender renomeia o prim
Mesh com o nome do *mesh data*, não do objeto.

## 5. Observações

- Texturas aéreas de 90 m ficam borradas a < 2 m da câmera (2 cm/px); para
  voos muito baixos prefira `terreno_campo_seco` (tileada) ou troque por uma
  textura de 3–4 m tileada no script.
- O processo do Isaac Sim 6.2 no Windows chama-se `kit.exe` (não
  `python.exe`): para matar um simulador preso, `taskkill /F /IM kit.exe`.

## 6. Pessoas no cenário de deslizamento (2026-12-03, issues #39/#40)

Todo o planejamento (sorteio por zonas, rodízio de assets, ground truth) está
no módulo **puro** `apps/isaac_app/standalone/scenario_people.py`, testado sem
Isaac em `tests/test_scenario_people.py`; o `main.py` só aplica o plano ao stage.

**Pedestres (IRA, `people.animated: true`)**
- Bug #39 (todos nascem na origem): no IRA 1.7.10, quando a consulta de ponto
  aleatório na NavMesh falha, `randomizer.get_random_position` devolve `None` e
  *todos* os agentes nascem em (0,0). O app agora passa `spawn_positions` e
  `spawn_orientations` explícitos, sorteados com `people.seed` nas
  `people.spawn_zones` (clareira, estrada, borda da mata) com z do `heightmap.json`;
  o IRA encaixa cada ponto na NavMesh mais próxima. `seed` do IRA = `people.seed`
  (antes era o relógio: execuções irreprodutíveis).
- NavMeshVolume do cenário ampliado de 40×40 m (só a clareira) para
  x[-56,36] y[-52,20] z[-3.5,10.5] (`make_ira_env.py`, entrada `nav` em `SPECIAL`);
  a encosta (>20°) fica fora e é onde ficam as vítimas.
- Aparência: `people.asset_exclude` tira do sorteio do IRA, **por nome exato**
  (`<pasta>/<arquivo>.usd`, issue #47), os assets de roupa branca/terno
  (reservados às vítimas); pedestres ficam com uniformes de polícia e obras.
  Substring solta (`Medical`) é erro de configuração: o IRA testa `agulha in url`
  e excluiria qualquer URL que a contenha.
- "Pedestres parados" era **falso alarme de medição**: o runtime
  `omni.anim.behavior.core` move os personagens no Fabric, não no USD, então o
  xform USD mostra sempre a pose de spawn. O diagnóstico (`PEOPLE_DIAG_S=25`,
  duas amostras em t e 2t) lê a posição pelo agente de comportamento
  (`get_world_translation`, velocidade e tarefa). Medido em headless: 10/10
  andando a 0,9–1,5 m/s (MoveTo/Idle), 5–9 m do spawn em 50 s.
- As posições de spawn vão para `runs/ground_truth/ground_truth_<cenario>_<seed>.json`
  em `pedestrians_spawn` (classe `pedestre`, com `zone`).

**Vítimas (`people.victims`)**
- `pose: deitada` (rotação 90° em X + yaw aleatório) em zonas de risco:
  `encosta` (x 12–28 m, declive 12–31°, z 1–7 m), `leque_de_lama`, `estrada`,
  `casa_colapsada`, `borda_da_mata`; `max_z_m: 9`; mantêm `min_distance_m`
  também dos pontos de spawn dos pedestres.
- `assets`: roupa branca (medical) e terno (business), em rodízio. No ground
  truth (schema 2) cada vítima leva `classe: vitima`, `asset`, `pose`,
  `yaw_deg`, `zona`.
- Descrição de alvo sugerida para o protocolo c01: "a person lying on the
  ground, possibly injured, wearing light-colored clothes".

Ideias ainda não implementadas: vítima parcialmente coberta por entulho;
uma vítima ao lado da pickup tombada; validar visualmente (GUI) que as vítimas
deitadas não afundam no barranco (ajustar `victims.z_offset_m` se preciso).