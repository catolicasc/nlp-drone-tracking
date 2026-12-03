
## A/B - com PX4, giro a 6 m, MAVROS use_sim_time:=false, 2a rodada com separacao drone parado (seed 1, c02)

- Resultado: **APROVADO**; ground truth `ground_truth_cenario_deslizamento_1.json`; pose da camera: `mavros`; janela 190 s; `image_raw` (960, 540) (esperado (960, 540)).
- Quadros com instancias: 2877; com deteccao: 794; **com vitima e pedestre no mesmo quadro: 494**; deteccoes por classe: `{'vitima': 966, 'pedestre': 1766}`.
- Associacao da pose ao quadro: `{'sem_pose': 31, 'recepcao': 2846}`; |dt| pose-quadro n=2846, mediana 0.011 s, p90 0.025, max 0.063.
- Base de tempo `imagens`: `2877`
- Base de tempo `clock_msgs`: `2878`
- Base de tempo `mavros_msgs`: `2760`
- Base de tempo `mavros_base`: `{'parede': 2760}`
- Base de tempo `clock_menos_imagem_s`: `{'n': 2877, 'mediana': 0.0, 'p90': 0.0, 'max': 0.031999999999982265, 'mediana_assinada': 0.0, 'identicos_1us': 2876, 'n_total': 2877}`
- Base de tempo `clock_menos_poses_s`: `{'n': 191, 'mediana': 0.00899999999998613, 'p90': 0.01300000000000523, 'max': 0.014000000000010004, 'mediana_assinada': 0.00899999999998613}`
- Base de tempo `mavros_base_dominante`: `parede`
- Base de tempo `associacao_agente`: `{'origem': 0, 'indisponivel': 2877, 'n': 2877, 'taxa_origem': 0.0, 'motivos': {'base temporal distinta': 2877}}`
- Base de tempo `pose_ultimo_carimbo_menos_clock_s`: `None`
- Base de tempo `mavros_taxa_hz_parede`: `14.543260758939981`
- Erro do centro da caixa (pedestre): n=808, mediana 16.4 px, p90 38.4, max 94.6; relativo a altura da caixa n=808, mediana 0.23 , p90 0.42, max 2.14; vies medio du=6.718684778004473, dv=-4.483869116715738; alvos a n=808, mediana 15.1 m, p90 27.2, max 36.2.
  - So com o drone quase parado (<= 1 grau de yaw em +-3 amostras de pose): n=618, mediana 15.7 px, p90 36.8, max 44.2; vies du=7.670005483427673, dv=-4.508297469243601.
- Erro do centro da caixa (vitima): n=946, mediana 29.4 px, p90 41.3, max 103.2; relativo a altura da caixa n=946, mediana 2.14 , p90 3.72, max 11.50; vies medio du=20.517536409916772, dv=4.609911797401153; alvos a n=946, mediana 26.3 m, p90 32.9, max 33.2.
  - So com o drone quase parado (<= 1 grau de yaw em +-3 amostras de pose): n=741, mediana 29.5 px, p90 40.3, max 46.5; vies du=22.497608752285714, dv=4.629242345808819.
- IoU aproximado, pedestre (caixa justa x prisma ideal): n=808, mediana 0.18 , p90 0.56, max 0.87.
- Varredura do deslocamento temporal das poses dos pedestres (mediana px): -0.6 s = 19.9, -0.5 s = 18.2, -0.4 s = 17.0, -0.3 s = 16.7, -0.2 s = 16.5, -0.1 s = 15.8, +0.0 s = 16.4, +0.1 s = 16.8, +0.2 s = 17.6, +0.3 s = 18.7, +0.4 s = 19.0, +0.5 s = 19.0, +0.6 s = 18.4; melhor = `{'deslocamento_s': -0.1, 'mediana_px': 15.808836811291723}`.
- Overlays: `overlay/quadro_t00220.584_ns220584000000.png`, `overlay/quadro_t00225.320_ns225320000000.png`, `overlay/quadro_t00226.824_ns226824000000.png`, `overlay/quadro_t00229.832_ns229832000000.png`, `overlay/quadro_t00236.872_ns236872000000.png`, `overlay/quadro_t00239.880_ns239880000000.png`, `overlay/quadro_t00245.288_ns245288000000.png`, `overlay/quadro_t00246.792_ns246792000000.png`
- Classes exigidas ['vitima', 'pedestre']: todas vistas.
