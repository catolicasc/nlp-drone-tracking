
## A/B - com PX4, giro a 6 m, MAVROS use_sim_time:=true (seed 1, c02)

- Resultado: **APROVADO**; ground truth `ground_truth_cenario_deslizamento_1.json`; pose da camera: `mavros`; janela 150 s; `image_raw` (960, 540) (esperado (960, 540)).
- Quadros com instancias: 2636; com deteccao: 945; **com vitima e pedestre no mesmo quadro: 339**; deteccoes por classe: `{'vitima': 966, 'pedestre': 1451}`.
- Associacao da pose ao quadro: `{'origem': 2636}`; |dt| pose-quadro n=2636, mediana 0.000 s, p90 0.000, max 0.096.
- Base de tempo `imagens`: `2637`
- Base de tempo `clock_msgs`: `2637`
- Base de tempo `mavros_msgs`: `2528`
- Base de tempo `mavros_base`: `{'simulacao': 2528}`
- Base de tempo `clock_menos_imagem_s`: `{'n': 2637, 'mediana': 0.0, 'p90': 0.0, 'max': 0.03200000000001069, 'mediana_assinada': 0.0, 'identicos_1us': 2636, 'n_total': 2637}`
- Base de tempo `clock_menos_poses_s`: `{'n': 175, 'mediana': 0.009999999999990905, 'p90': 0.014000000000010004, 'max': 0.01500000000001478, 'mediana_assinada': 0.009999999999990905}`
- Base de tempo `mavros_base_dominante`: `simulacao`
- Base de tempo `pose_menos_imagem_s`: `{'n': 2637, 'mediana': 0.0, 'p90': 0.0, 'max': 0.09600000000000364, 'mediana_assinada': 0.0, 'dentro_da_tolerancia': 2637, 'n_total': 2637, 'tolerancia_s': 0.1}`
- Base de tempo `associacao_agente`: `{'origem': 2634, 'indisponivel': 3, 'n': 2637, 'taxa_origem': 0.9988623435722411, 'motivos': {'sem pose de origem anterior ao frame': 3}}`
- Base de tempo `pose_ultimo_carimbo_menos_clock_s`: `-0.03200000000003911`
- Base de tempo `mavros_taxa_hz_parede`: `16.874370452909208`
- Erro do centro da caixa (pedestre): n=807, mediana 12.5 px, p90 28.0, max 68.6; relativo a altura da caixa n=807, mediana 0.20 , p90 0.40, max 1.18; vies medio du=-1.2211043456552488, dv=-3.567973197914995; alvos a n=807, mediana 25.9 m, p90 27.3, max 32.9.
  - So com o drone quase parado (<= 1 grau de yaw em +-3 amostras de pose): n=618, mediana 11.8 px, p90 25.1, max 35.5; vies du=-3.9710997117176134, dv=-3.6173091361155087.
- Erro do centro da caixa (vitima): n=945, mediana 26.9 px, p90 41.1, max 103.4; relativo a altura da caixa n=945, mediana 2.02 , p90 3.66, max 9.40; vies medio du=23.816348932272945, dv=6.802512936424506; alvos a n=945, mediana 26.4 m, p90 32.9, max 33.2.
  - So com o drone quase parado (<= 1 grau de yaw em +-3 amostras de pose): n=738, mediana 26.9 px, p90 39.0, max 45.5; vies du=22.478654599998038, dv=6.864937926860861.
- IoU aproximado, pedestre (caixa justa x prisma ideal): n=807, mediana 0.20 , p90 0.60, max 0.81.
- Vies estatico (mediana de todos os alvos): `{'du': 11.338067059838096, 'dv': 1.3057170940986538, 'n': 1752}`; erro residual sem ele: pedestre n=807, mediana 17.8 px, p90 31.4, max 57.7; vitima n=945, mediana 23.9 px, p90 41.2, max 92.0; IoU aproximado do pedestre sem o vies: n=807, mediana 0.11 , p90 0.61, max 0.82.
- du mediano por faixa de yaw da pose (graus): `{'45': {'n': 145, 'mediana': 25.53672136852805}, '90': {'n': 310, 'mediana': 34.35669384238014}, '135': {'n': 161, 'mediana': 26.027328729173917}, '180': {'n': 323, 'mediana': 30.813509946119723}, '225': {'n': 321, 'mediana': -6.058026481065895}, '270': {'n': 485, 'mediana': -18.774533968317996}, '315': {'n': 7, 'mediana': -1.4628355490456215}}`.
- Varredura do deslocamento temporal das poses dos pedestres (mediana px): -0.6 s = 10.7, -0.5 s = 10.3, -0.4 s = 10.2, -0.3 s = 10.7, -0.2 s = 11.7, -0.1 s = 12.4, +0.0 s = 12.5, +0.1 s = 12.5, +0.2 s = 12.5, +0.3 s = 12.0, +0.4 s = 11.7, +0.5 s = 11.6, +0.6 s = 11.7; melhor = `{'deslocamento_s': -0.4, 'mediana_px': 10.249139753078891}`.
- Overlays: `overlay/quadro_t00214.280_ns214280000000.png`, `overlay/quadro_t00217.288_ns217288000000.png`, `overlay/quadro_t00224.008_ns224008000000.png`, `overlay/quadro_t00225.512_ns225512000000.png`, `overlay/quadro_t00230.536_ns230536000000.png`, `overlay/quadro_t00232.040_ns232040000000.png`, `overlay/quadro_t00238.984_ns238984000000.png`, `overlay/quadro_t00243.496_ns243496000000.png`
- Classes exigidas ['vitima', 'pedestre']: todas vistas.
