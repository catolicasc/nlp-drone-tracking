"""Nucleo sem ROS do gravador de execucoes (ciclo de vida de um run em disco).

O no `v2_run_recorder` so traduz mensagens ROS em chamadas deste objeto, o que
permite testar abertura/fechamento de runs, ground truth por run e invalidacao
com pytest puro (sem rclpy). A montagem do manifest continua em `run_manifest`.
"""

from __future__ import annotations

import csv
import json
import time
from pathlib import Path
from typing import Any, Callable

from .ground_truth import proveniencia
from .run_manifest import CONF_MIN_C01, ORCAMENTO_S_C01, build_manifest, proximo_run

CarregarGt = Callable[[], "tuple[dict[str, Any] | None, Path | None, str]"]


class RunRecorderCore:
    def __init__(
        self,
        *,
        campanha_dir: Path,
        campanha: str,
        seed: int,
        condicao: str,
        config: dict[str, Any],
        commit: str,
        carregar_gt: CarregarGt,
        fp_raio_m: float = 15.0,
        pose_period_s: float = 0.2,
        orcamento_s: float = ORCAMENTO_S_C01,
        yolo_conf_min: float | None = CONF_MIN_C01,
        log: Callable[[str], None] | None = None,
    ) -> None:
        self.campanha_dir = Path(campanha_dir)
        self.campanha = campanha
        self.seed = int(seed)
        self.condicao = condicao
        self.config = dict(config)
        self.commit = commit
        self.fp_raio_m = float(fp_raio_m)
        self.pose_period_s = float(pose_period_s)
        self.orcamento_s = float(orcamento_s)
        self.yolo_conf_min = yolo_conf_min
        self._carregar_gt = carregar_gt
        self._log = log or (lambda _msg: None)

        self.run_dir: Path | None = None
        self.eventos: list[dict[str, Any]] = []
        self.pose_rows: list[dict[str, Any]] = []
        self.range_rows: list[dict[str, Any]] = []
        self.t0_wall = 0.0
        self.t0_sim: float | None = None
        self.sim_now: float | None = None
        self.t0_mono = 0.0
        self.mission_id: str | None = None
        self.diagnosticos: list[dict[str, Any]] = []  # tambem em <campanha>/diagnostico.jsonl
        # qualidade do /clock durante o run (C10): mensagens, regressoes e ultimo avanco (monotonico)
        self._clk_msgs = 0
        self._clk_regress = 0
        self._clk_ultimo_avanco_mono: float | None = None
        self._clk_pausa_max_s = 0.0   # maior intervalo sem avanco do /clock DENTRO da run (C10)
        self._last_pose_t = 0.0
        self._status_log = None
        self._pose_f = None
        self._pose_csv = None
        self._range_f = None
        self._range_csv = None
        self._gt: dict[str, Any] | None = None
        self._gt_path: Path | None = None
        self._gt_problema = ""
        self.campanha_dir.mkdir(parents=True, exist_ok=True)

    # ------------------------------------------------------------ entradas
    def on_clock(self, sim_s: float, t_mono: float | None = None) -> None:
        sim_s = float(sim_s)
        t_mono = time.monotonic() if t_mono is None else float(t_mono)
        if self.run_dir is not None:
            self._clk_msgs += 1
            if self.sim_now is not None and sim_s < self.sim_now - 1e-9:
                self._clk_regress += 1
        if self.sim_now is None or sim_s > self.sim_now + 1e-9:
            if self.run_dir is not None and self._clk_ultimo_avanco_mono is not None:
                # pausa no meio da run: o clock parou e voltou; so o fim congelado nao basta
                self._clk_pausa_max_s = max(self._clk_pausa_max_s, t_mono - self._clk_ultimo_avanco_mono)
            self._clk_ultimo_avanco_mono = t_mono
        self.sim_now = sim_s

    def on_pose(self, x: float, y: float, z: float, t_wall: float) -> None:
        if self.run_dir is None:
            return
        if t_wall - self._last_pose_t < self.pose_period_s:
            return
        self._last_pose_t = t_wall
        row = {
            "t_s": round(t_wall - self.t0_wall, 3),
            "t_sim_s": round(self.sim_now - self.t0_sim, 3) if (self.sim_now is not None and self.t0_sim is not None) else None,
            "x": round(float(x), 3),
            "y": round(float(y), 3),
            "z": round(float(z), 3),
        }
        self.pose_rows.append(row)
        if self._pose_csv:
            self._pose_csv.writerow([row["t_s"], row["t_sim_s"], row["x"], row["y"], row["z"]])

    def on_range(self, rng: float, t_wall: float) -> None:
        if self.run_dir is None:
            return
        # mesma precisao do CSV (3 casas): a pontuacao do recorder e a da reconstrucao a partir do range_down.csv
        # coincidem (#63 item 8; 0,2996 m vira 0,3 nos dois caminhos)
        row = {"t_s": round(t_wall - self.t0_wall, 3), "range": round(float(rng), 3)}
        self.range_rows.append(row)
        if self._range_csv:
            self._range_csv.writerow([row["t_s"], row["range"]])

    def on_status(self, ev: dict[str, Any], t_wall: float | None = None, t_mono: float | None = None) -> None:
        if not isinstance(ev, dict):
            return
        ev = dict(ev)
        ev["_t"] = time.time() if t_wall is None else float(t_wall)
        ev["_m"] = time.monotonic() if t_mono is None else float(t_mono)  # intervalos de parede
        ev["_ts"] = self.sim_now  # tempo de simulacao na recepcao (None sem /clock)
        kind = ev.get("event")
        mid = ev.get("mission_id")
        if kind == "started":
            if self.run_dir is not None:
                # missao nova sem terminal da anterior: o erro sintetico entra NOS EVENTOS do run fechado
                self._encerrar_sintetico("started recebido antes de finished", ev)
            self._abrir_run(ev)
        elif self.run_dir is None:
            if kind in ("finished", "error"):
                self._diagnostico("terminal_orfao", ev)  # nao inventa run: a perda fica registrada
            return
        elif mid is not None and self.mission_id is not None and mid != self.mission_id:
            # evento atrasado/misturado de OUTRA missao (ex.: finished de A com B aberto): nunca fecha B
            self._diagnostico("evento_de_outra_missao", ev)
            return
        elif mid is None and self.mission_id is not None and kind in ("finished", "error"):
            # terminal SEM mission_id com o run aberto IDENTIFICADO (C9): nao se sabe de que missao e; aceitar
            # fecharia B com o terminal de outra missao. Orfao diagnosticado; o run segue aberto.
            self._diagnostico("terminal_sem_mission_id", ev)
            return
        self._anexar(ev)
        if kind in ("finished", "error"):
            self._fechar_run(ev)

    def _anexar(self, ev: dict[str, Any]) -> None:
        self.eventos.append(ev)
        if self._status_log:
            self._status_log.write(json.dumps(ev, ensure_ascii=False) + "\n")
            self._status_log.flush()

    def _diagnostico(self, tipo: str, ev: dict[str, Any]) -> None:
        """Eventos que nao pertencem a nenhum run aberto: ficam em <campanha>/diagnostico.jsonl."""
        resumo = {k: ev[k] for k in ("event", "tool", "mission_id", "success", "summary", "error", "task") if k in ev}
        linha = {
            "t": ev.get("_t"), "tipo": tipo, "run_aberto": self.run_dir.name if self.run_dir else None,
            "missao_aberta": self.mission_id, "evento": resumo,
        }
        self.diagnosticos.append(linha)
        try:
            with (self.campanha_dir / "diagnostico.jsonl").open("a", encoding="utf-8") as f:
                f.write(json.dumps(linha, ensure_ascii=False, default=str) + "\n")
        except OSError as exc:
            self._log(f"diagnostico nao gravado: {exc}")
        self._log(f"diagnostico {tipo}: {resumo}")

    def _encerrar_sintetico(self, motivo: str, ev: dict[str, Any]) -> Path:
        """Fecha o run aberto com um `error` sintetico incluido na MESMA trilha que o builder consome."""
        sint = {
            "event": "error", "error": motivo, "sintetico": True, "mission_id": self.mission_id,
            "_t": ev.get("_t", time.time()), "_m": ev.get("_m", time.monotonic()), "_ts": self.sim_now,
        }
        self._anexar(sint)
        return self._fechar_run(sint, invalida=motivo)

    # ------------------------------------------------------------ ciclo do run
    def _abrir_run(self, ev: dict[str, Any]) -> None:
        run = proximo_run(self.campanha_dir, self.seed)
        self.run_dir = self.campanha_dir / run
        self.run_dir.mkdir(parents=True, exist_ok=False)
        self.eventos = []
        self.pose_rows = []
        self.range_rows = []
        self.mission_id = ev.get("mission_id")
        self.t0_wall = float(ev["_t"])
        self.t0_mono = float(ev["_m"])
        self.t0_sim = self.sim_now
        self._clk_msgs = 0
        self._clk_regress = 0
        self._clk_pausa_max_s = 0.0
        if self.sim_now is not None:  # as pausas da run contam a partir do `started`, nao de antes dele
            self._clk_ultimo_avanco_mono = self.t0_mono
        # Ground truth carregado e VALIDADO agora (seed/terreno/completude), nunca no construtor:
        # um boot novo do Isaac entre dois runs troca o snapshot (issue #32, C3).
        self._gt, self._gt_path, self._gt_problema = self._carregar_gt()
        if self._gt_problema:
            self._log(f"ground truth RECUSADO: {self._gt_problema}")
        elif self._gt_path:
            self._log(f"ground truth: {self._gt_path}")
        self._status_log = (self.run_dir / "status.log").open("w", encoding="utf-8")
        self._pose_f = (self.run_dir / "pose.csv").open("w", encoding="utf-8", newline="")
        self._pose_csv = csv.writer(self._pose_f)
        self._pose_csv.writerow(["t_s", "t_sim_s", "x", "y", "z"])
        self._range_f = (self.run_dir / "range_down.csv").open("w", encoding="utf-8", newline="")
        self._range_csv = csv.writer(self._range_f)
        self._range_csv.writerow(["t_s", "range_m"])
        self._log(f"run aberto: {self.run_dir}")

    def _fechar_arquivos(self) -> None:
        for f in (self._status_log, self._pose_f, self._range_f):
            if f:
                f.close()
        self._status_log = self._pose_f = self._pose_csv = self._range_f = self._range_csv = None

    def _fechar_run(self, ev: dict[str, Any], invalida: str = "") -> Path:
        assert self.run_dir is not None
        run_dir = self.run_dir
        t1 = float(ev.get("_t", time.time()))
        t1_mono = float(ev.get("_m", time.monotonic()))
        congelado = None
        if self.sim_now is not None and self._clk_ultimo_avanco_mono is not None:
            congelado = max(t1_mono - self._clk_ultimo_avanco_mono, 0.0)   # bruto: o limite do scorer e inclusivo (#55 C10)
        clock = {"mensagens": self._clk_msgs, "regressoes": self._clk_regress, "congelado_s": congelado,
                 "pausa_max_s": self._clk_pausa_max_s}   # bruto, sem arredondar
        self._fechar_arquivos()
        arquivos = ["pose.csv", "range_down.csv", "status.log"]
        if self._gt is not None:
            (run_dir / "ground_truth.json").write_text(json.dumps(self._gt, ensure_ascii=False, indent=2), encoding="utf-8")
            arquivos.append("ground_truth.json")
        config = dict(self.config)
        config["ground_truth"] = proveniencia(self._gt, self._gt_path)
        manifest = build_manifest(
            campanha=self.campanha,
            run=run_dir.name,
            seed=self.seed,
            condicao=self.condicao,
            eventos=self.eventos,
            pose_rows=self.pose_rows,
            range_rows=self.range_rows,
            ground_truth=self._gt,
            gt_problema=self._gt_problema,
            invalida_motivo=invalida,
            config=config,
            commit_tracking=self.commit,
            t0_wall=self.t0_wall,
            t1_wall=t1,
            t0_sim=self.t0_sim,
            t1_sim=self.sim_now,
            t0_mono=self.t0_mono,
            t1_mono=t1_mono,
            clock=clock,
            fp_raio_m=self.fp_raio_m,
            orcamento_s=self.orcamento_s,
            yolo_conf_min=self.yolo_conf_min,
            arquivos=arquivos,
        )
        (run_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
        r = manifest["resultado"]
        self._log(
            f"run fechado: {run_dir.name} | valida={manifest['valida']} sucesso={r['sucesso']} termino={r['termino']} "
            f"passos={r['passos']} ttd={r['t_primeira_deteccao_s']} fp={manifest['deteccao']['falsos_positivos']}"
        )
        self.run_dir = None
        self.mission_id = None
        self._gt, self._gt_path, self._gt_problema = None, None, ""
        return run_dir

    def shutdown(self) -> None:
        """Encerramento com run aberto: grava o manifest parcial do PROPRIO run, marcado invalido."""
        if self.run_dir is None:
            return
        self._log("encerrando com run aberto: gravando manifest parcial (valida=false)")
        # valida/motivo gravados no manifest do PROPRIO run durante o fechamento (nada de reabrir
        # "o ultimo diretorio" por ordem de string: run_999 > run_1000 lexicalmente).
        self._encerrar_sintetico(
            "recorder encerrado antes de finished", {"_t": time.time(), "_m": time.monotonic()}
        )
