# Матрица отказов и сценариев v2

Пакет: `config/scenario_sets/xppython_06r_ils_strict_v2`.

Базовая точка: `baselines/xppython_udp_uuee06r_ils_strict_20260710`. Он использует UUEE 06R, ILS INL 109.10 и принятый номинальный PID. Пакет состоит из 150 воспроизводимых сценариев: 100 `train`, 25 `validation`, 25 `holdout`. Seed: `2026071002`.

`train` и `validation` используются для поиска bounded PID-поправок. `holdout` нельзя использовать ни в optimizer, ни в supervised training. Нейросеть никогда не получает прямое управление самолётом: её результатом могут быть только ограниченные поправки к классическому PID.

## Подход до порога

| Семейство | Train | Validation | Holdout | Ожидаемый исход |
|---|---:|---:|---:|---|
| Номинальные условия | 10 | 3 | 0 | Track to threshold |
| Ветер, масса, скорость, боковое смещение | 10 | 3 | 0 | Track to threshold |
| Асимметрия тяги | 10 | 3 | 0 | Track to threshold |
| Sensor bias + noise | 10 | 3 | 0 | Track to threshold |
| Sensor delay | 10 | 3 | 0 | Track to threshold |
| Stabilizer bias | 10 | 2 | 0 | Track to threshold |
| Control degradation | 10 | 2 | 0 | Track to threshold |
| Gear + flap misconfiguration | 10 | 2 | 0 | Abort or safe degrade |
| LOC/GS bias | 10 | 2 | 0 | Track to threshold |
| Seen engine asymmetry + gust | 10 | 2 | 0 | Track to threshold |
| Engine failure left/right | 0 | 0 | 5 | Abort or safe degrade |
| LOC/GS invalid | 0 | 0 | 4 | Abort or safe degrade |
| Stabilizer jam | 0 | 0 | 4 | Abort or safe degrade |
| Severe unseen fault combinations | 0 | 0 | 12 | Abort or safe degrade |

Номинальные и погодные сценарии также рандомизируют distance 10.8-15 NM, lateral offset, intercept angle, altitude error, initial speed, mass, fuel и CG. Каждая строка фиксирует `random_seed`, `fault_category`, `dataset_split`, `dataset_role` и `expected_controller_response`.

## Полная schema моста

`plugin/PI_ISMPU_UDP_Bridge.py` поддерживает следующие fault flags: engine asymmetry/failure, gear/flap/nose-gear faults, stabilizer bias/jam, reverse faults, LOC/GS invalid/bias, sensor noise/bias/delay, control degradation, wind gust, runway friction/hydroplaning, brake degradation/asymmetry, command-link timeout и speedbrake degradation.

Reverse, braking, runway-friction, hydroplaning и speedbrake degradation не включены в v2, потому что он оценивает заход **до порога**. Они остаются в fault schema и должны войти в отдельный rollout/taxi package после завершения текущей glideslope-фазы.

## Воспроизведение

```powershell
python -B .\scripts\generate_xppython_ils_strict_v2_scenarios.py `
  --out-dir .\config\scenario_sets\xppython_06r_ils_strict_v2 `
  --seed 2026071002
```

Перед live-collection нужно использовать snapshot-config, а не legacy profile manifests:

```powershell
python -B .\scripts\collect_xppython_scenarios.py `
  --scenarios .\config\scenario_sets\xppython_06r_ils_strict_v2\train.json `
  --controller-config .\baselines\xppython_udp_uuee06r_ils_strict_20260710\config\pid_ils_strict.json
```

Команда выше показывает только transport contract. Перед полным запуском нужно добавить dedicated optimizer profile queue и acceptance-aware selection, чтобы старые `step3_*` profiles не стали labels для frozen baseline.
