# Patches do Pegasus Simulator

O Pegasus (PR #144, Isaac Sim 6.x) fica em `C:\projs\PegasusSimulator` (checkout git, `pip install -e`). Os
patches abaixo ficam fora do repositorio dele; reaplique-os depois de atualizar o checkout. **Ordem importa**
(o segundo parte do estado do primeiro):

```bash
git -C C:/projs/PegasusSimulator apply --check scripts/patches/pegasus-rigidprim-cache.patch   # ver se aplica
git -C C:/projs/PegasusSimulator apply scripts/patches/pegasus-rigidprim-cache.patch
git -C C:/projs/PegasusSimulator apply scripts/patches/pegasus-fast-step.patch
```

(rode a partir da raiz do submodulo `npl-drone-tracking`, ou passe o caminho absoluto dos `.patch`).

| Patch | O que faz | Efeito |
| --- | --- | --- |
| `pegasus-rigidprim-cache.patch` | Reaproveita o `RigidPrim` de cada rotor (era recriado a cada passo de fisica, ~1 ms) e so chama `set_dof_velocities` quando a velocidade-alvo da helice muda. | issue #1 |
| `pegasus-fast-step.patch` | (1) forca dos 4 rotores + torque de reacao + arrasto viram **um** wrench no `/body`, aplicado em **uma** chamada direta a view de tensores com buffers pre-alocados (eram 6 `apply_forces_and_torques_at_pos` por passo); (2) pose/velocidade lidas direto de `get_transforms`/`get_velocities` (sem USD, sem arrays warp intermediarios; o quaternion e o do passo corrente, nao o do USD); (3) `scipy.Rotation` trocado por quaternion/matriz numpy em `State`, IMU e magnetometro (~13 `Rotation` por passo). Chave `PEGASUS_FAST_IO=0` volta ao caminho original (comparacao A/B). | issue #44 |

Equivalencia fisica do wrench unico: o rotor so gira em torno do proprio eixo z e a forca e aplicada ao longo
dele, entao `F = sum f_i z_i` e `T = sum p_i x f_i z_i + [0, 0, Mz]` no frame do `/body` (posicoes/eixos lidos do
USD uma vez, no `start()`) produzem o mesmo movimento do corpo que aplicar cada forca no link do rotor
(massa do rotor ~ 2 g). Os testes de voo (`scripts/v2_flight_check.sh`) confirmam a equivalencia.

Para regenerar um patch depois de editar o Pegasus: `git -C C:/projs/PegasusSimulator diff > scripts/patches/<nome>.patch`
(com o estado anterior ja no indice: `git add extensions` antes das edicoes e `git reset -q` no fim).
