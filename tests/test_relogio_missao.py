"""RelogioMissao (#71): os tres regimes do relogio da missao, sem ROS."""
from v2_vlm_drone.relogio_missao import RelogioMissao


def _relogio(deadline=600.0, teto=3600.0, t0_sim=100.0):
    r = RelogioMissao()
    r.iniciar(1000.0, t0_sim, deadline, teto)
    return r


def test_antes_de_iniciar_nada_estoura():
    r = RelogioMissao()
    assert r.decorrido(5.0, None, False) == (0.0, "parede")
    assert r.excedido(5.0, None, False) == (False, "")
    assert r.restante(5.0, None, False) is None


def test_sim_vivo_conta_no_clock_de_simulacao():
    r = _relogio()
    assert r.decorrido(1010.0, 399.0, True) == (299.0, "simulacao")
    assert r.excedido(1010.0, 699.0, True) == (False, "")
    estourou, motivo = r.excedido(1010.0, 701.0, True)
    assert estourou and "601" in motivo and "simulacao" in motivo
    assert r.restante(1010.0, 400.0, True) == 300.0


def test_sim_parado_cai_para_parede():
    r = _relogio()
    assert r.decorrido(1100.0, 150.0, False) == (100.0, "parede")
    assert r.excedido(1601.0, 150.0, False)[0] is True
    assert r.restante(1100.0, 150.0, False) == 500.0
    sem_t0_sim = _relogio(t0_sim=None)  # missao iniciada sem /clock: parede mesmo com sim vivo depois
    assert sem_t0_sim.decorrido(1050.0, 900.0, True) == (50.0, "parede")


def test_sem_orcamento_so_vale_o_teto_de_parede():
    r = _relogio(deadline=None, teto=120.0)
    assert r.excedido(1100.0, 5000.0, True) == (False, "")
    assert r.restante(1100.0, 5000.0, True) == 20.0
    estourou, motivo = r.excedido(1121.0, 101.0, True)
    assert estourou and "teto de parede" in motivo and r.restante(1121.0, 101.0, True) < 0.0


def test_clock_congelado_e_pego_pelo_teto_e_restante_e_o_minimo():
    r = _relogio(deadline=600.0, teto=3600.0)
    # sim avancou 10 s em 4000 s de parede: orcamento folgado, mas o teto de parede estoura
    assert "teto de parede" in r.excedido(5000.0, 110.0, True)[1]
    assert r.restante(4590.0, 110.0, True) == 3600.0 - 3590.0  # manda o teto (10 s), nao os 590 s do orcamento
