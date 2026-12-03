"""Resumo de um run do smoke: resumo_run.py <run_dir>... -> sim_rate, duracao, gt_por_frame, associacao, reinicios, recuo_clock."""
import json, sys
for d in sys.argv[1:]:
    m = json.load(open(f"{d}/manifest.json", encoding="utf-8"))
    c, dt, r = m["config"], m["deteccao"], m["resultado"]
    cf = dt.get("confirmacoes", [])
    print(f"{d.split('/')[-1]}: cond={m['condicao']} valida={m['valida']} termino={r.get('termino')} sim_rate={c.get('sim_rate')} relogio={c.get('relogio')} "
          f"t_missao_sim_s={r.get('t_missao_sim_s')} t_missao_parede_s={r.get('t_missao_parede_s')} gt_por_frame={dt.get('gt_por_frame')} "
          f"anomalias={m.get('anomalias')} clock={c.get('clock')} assoc={[x.get('associacao') for x in cf]} motivo={[ (x.get('motivo_associacao') or '')[:70] for x in cf]} "
          f"pose_dt_s={[x.get('pose_dt_s') for x in cf]} passos={r.get('passos')} classe={[x.get('classe') for x in cf]} instancia={[x.get('classe_instancia') for x in cf]}")
